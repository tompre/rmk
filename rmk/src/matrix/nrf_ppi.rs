//! nRF52840 col2row matrix that debounces watched keys in hardware, so the CPU sleeps while keys are held.
//!
//! RTC2 pulses the drive pins of watched keys once per ~1 ms cycle. PPI routes each pulse's sense edge
//! to a per-key TIMER counter, which counts consecutive cycles without an edge. Counter compares wake
//! the CPU. See `PPI_MATRIX_CONCEPT.md` for the design.
//!
//! The matrix owns RTC2, TIMER1–4 and EGU1 through [`Peripherals`]. It also uses GPIOTE channels 0–7, PPI
//! channels 0–16 and PPI groups 0–3, which nothing else in RMK claims.

use core::future::{pending, poll_fn};
use core::sync::atomic::{AtomicBool, Ordering};
use core::task::Poll;

use embassy_futures::select::{Either3, select_array, select3};
use embassy_nrf::gpio::{Input, InterruptHandler as GpioInterruptHandler, Level, Output, OutputDrive, Pin, Pull};
use embassy_nrf::gpiote::GpiotePin;
use embassy_nrf::interrupt::Priority;
use embassy_nrf::interrupt::typelevel::{self, Binding, Handler, Interrupt};
use embassy_nrf::mode::Async;
use embassy_nrf::pac::gpiote::vals::{Mode as GpioteMode, Outinit, Polarity};
use embassy_nrf::{Peri, pac, peripherals};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};
use heapless::Vec;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyboardEvent, publish_event_async};
use crate::input_device::InputDevice;
use crate::matrix::MatrixTrait;

/// One counter per watched key.
const TIMERS: [pac::timer::Timer; 4] = [pac::TIMER1, pac::TIMER2, pac::TIMER3, pac::TIMER4];
const MAX_WATCHED: usize = TIMERS.len();
/// RTC2 ticks per scan cycle: 32 ticks of 30.5 µs, one debounce sample per ~1 ms.
const CYCLE_TICKS: u32 = 32;
/// PPI channels 17–31 belong to MPSL and the SoftDevice Controller.
const PPI_CHANNELS: usize = 17;
const GPIOTE_CHANNELS: usize = 8;
/// EGU1 event that advances the scan to the next drive pin.
const EGU_WINDOW_END: usize = 0;
/// EGU1 event for a sense edge in a window where no watched key explains it.
const EGU_UNKNOWN_KEY: usize = 1;
/// Counter value after one cycle without a sense edge.
const FIRST_ABSENCE: u32 = 2;
/// Counter value after `DEBOUNCE_THRESHOLD` cycles without a sense edge.
const CONFIRMED_ABSENCE: u32 = DEBOUNCE_THRESHOLD as u32 + 1;
const _: () = core::assert!(
    CONFIRMED_ABSENCE > FIRST_ABSENCE,
    "the PPI matrix needs a debounce time of at least 2 ms"
);
const DEBOUNCE_TIME: Duration = Duration::from_millis(DEBOUNCE_THRESHOLD as u64);
/// RTC tasks take effect up to ~46 µs late. Waiting this long after STOP keeps a restart from racing it.
const RTC_TASK_DELAY: Duration = Duration::from_micros(62);
/// The matrix logs its stats at the first wake after this much time.
const STATS_INTERVAL: Duration = Duration::from_secs(10);
/// Stats buckets: idle or 0 keys, 1–4 drive pins or keys, and polling or 5+ keys.
const STATS_BUCKETS: usize = MAX_WATCHED + 2;

static WAKER: AtomicWaker = AtomicWaker::new();
static WOKEN: AtomicBool = AtomicBool::new(false);

/// Per-key values, indexed `[col][row]`.
type Grid<T, const ROW: usize, const COL: usize> = [[T; ROW]; COL];

/// Wakes the matrix. Bind it to TIMER1–4 and EGU1_SWI1.
pub struct InterruptHandler;

macro_rules! impl_wake_interrupt {
    ($($irq:ident => $peripheral:ident),*) => {$(
        impl Handler<typelevel::$irq> for InterruptHandler {
            unsafe fn on_interrupt() {
                // The events stay set for the matrix to read.
                pac::$peripheral.intenclr().write(|w| w.0 = u32::MAX);
                // Flush the write so the interrupt doesn't pend again on return.
                pac::$peripheral.intenclr().read();
                WOKEN.store(true, Ordering::Release);
                WAKER.wake();
            }
        }
    )*};
}
impl_wake_interrupt!(TIMER1 => TIMER1, TIMER2 => TIMER2, TIMER3 => TIMER3, TIMER4 => TIMER4, EGU1_SWI1 => EGU1);

/// Matrix input pin together with the pin number GPIOTE needs.
pub struct SensePin {
    pin: Input<'static, Async>,
    id: u8,
}

impl SensePin {
    pub fn new<T: GpiotePin>(
        pin: Peri<'static, T>,
        irq: impl Binding<T::Interrupt, GpioInterruptHandler<T>> + 'static,
    ) -> Self {
        let id = pin.psel_bits().0 as u8;
        Self {
            pin: Input::new_async(pin, irq, Pull::Down),
            id,
        }
    }

    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
}

/// Matrix output pin together with the pin number GPIOTE needs.
pub struct DrivePin {
    pin: Output<'static>,
    id: u8,
}

impl DrivePin {
    pub fn new(pin: Peri<'static, impl Pin>) -> Self {
        let id = pin.psel_bits().0 as u8;
        Self {
            pin: Output::new(pin, Level::Low, OutputDrive::Standard),
            id,
        }
    }

    pub fn set_high(&mut self) {
        self.pin.set_high();
    }

    pub fn set_low(&mut self) {
        self.pin.set_low();
    }
}

/// Peripherals the matrix drives through their registers. Owning them keeps other drivers off them.
pub struct Peripherals {
    pub rtc: Peri<'static, peripherals::RTC2>,
    pub timers: (
        Peri<'static, peripherals::TIMER1>,
        Peri<'static, peripherals::TIMER2>,
        Peri<'static, peripherals::TIMER3>,
        Peri<'static, peripherals::TIMER4>,
    ),
    pub egu: Peri<'static, peripherals::EGU1>,
}

#[derive(Clone, Copy, PartialEq)]
enum KeyState {
    /// Reads pressed but isn't reported yet. The press is reported at `deadline` unless the key reads
    /// released first.
    Pending { deadline: Instant },
    /// Reported pressed.
    Held,
}

#[derive(Clone, Copy)]
struct Watch {
    row: usize,
    col: usize,
    state: KeyState,
}

/// Keys the hardware debounces. The key in slot `i` counts in `TIMERS[i]`.
#[derive(Clone, Copy, Default)]
struct Watches([Option<Watch>; MAX_WATCHED]);

impl Watches {
    fn iter(&self) -> impl Iterator<Item = (usize, Watch)> + '_ {
        self.0.iter().enumerate().filter_map(|(slot, w)| Some((slot, (*w)?)))
    }

    fn contains(&self, row: usize, col: usize) -> bool {
        self.iter().any(|(_, w)| (w.row, w.col) == (row, col))
    }

    fn drives(&self, col: usize) -> bool {
        self.iter().any(|(_, w)| w.col == col)
    }

    fn senses(&self, row: usize) -> bool {
        self.iter().any(|(_, w)| w.row == row)
    }
}

/// Software debouncing for when the down keys don't fit the hardware.
struct Polling<const ROW: usize, const COL: usize> {
    /// Consecutive samples that disagree with the reported state.
    streaks: Grid<u16, ROW, COL>,
    /// Key index where the next pass continues, after the key that returned a transition.
    resume: usize,
}

impl<const ROW: usize, const COL: usize> Polling<ROW, COL> {
    /// Sample every key once and return the first key, as `(row, col)`, whose new level has lasted
    /// `DEBOUNCE_THRESHOLD` samples.
    fn next_transition(
        &mut self,
        raw: &Grid<bool, ROW, COL>,
        reported: &Grid<bool, ROW, COL>,
    ) -> Option<(usize, usize)> {
        for key in self.resume..ROW * COL {
            let (col, row) = (key / ROW, key % ROW);
            let streak = &mut self.streaks[col][row];
            *streak = if raw[col][row] == reported[col][row] {
                0
            } else {
                *streak + 1
            };
            if *streak >= DEBOUNCE_THRESHOLD {
                *streak = 0;
                self.resume = key + 1;
                return Some((row, col));
            }
        }
        self.resume = 0;
        None
    }
}

/// What ended a sleep.
#[derive(Clone, Copy)]
enum Wake {
    /// A key press while nothing was watched.
    Idle,
    /// The next polling sample is due.
    Poll,
    /// A press on an unwatched sense pin.
    Port,
    /// A press deadline passed.
    Deadline,
    /// A counter compare or the EGU unknown-key event.
    Interrupt,
}

/// Counters for checking the matrix on hardware, logged and reset every `STATS_INTERVAL`.
#[derive(Default)]
struct Counts {
    awake: Duration,
    /// Time asleep while idle, with 1–4 drive pins in hardware, and while polling.
    asleep: [Duration; STATS_BUCKETS],
    /// Time with 0–4 and with 5 or more keys down.
    keys_down: [Duration; STATS_BUCKETS],
    idle_wakes: u32,
    port_wakes: u32,
    deadline_wakes: u32,
    first_absence_wakes: u32,
    release_wakes: u32,
    unknown_key_wakes: u32,
    /// Hardware wakes without a counter or EGU event to explain them.
    spurious_wakes: u32,
    /// Restarts that had to wait for RTC2 to settle.
    restart_waits: u32,
    presses: u32,
    releases: u32,
    /// Press debounces restarted by a missed edge.
    press_restarts: u32,
    /// Pending keys that read released before their deadline.
    short_taps: u32,
    polling_entries: u32,
    /// Times the RTC2 counter ran past CC1, which stalls the scan.
    rtc_overruns: u32,
    /// Shortest and longest time from first absence to confirmed release.
    release_ms: Option<(u64, u64)>,
}

struct Stats {
    since: Instant,
    /// End of the last sleep, where the matrix started running on the CPU.
    woke_at: Instant,
    /// When each held key's first absence woke the CPU. Kept across log intervals.
    absent_since: [Option<Instant>; MAX_WATCHED],
    counts: Counts,
}

impl Stats {
    fn new() -> Self {
        let now = Instant::now();
        Self {
            since: now,
            woke_at: now,
            absent_since: [None; MAX_WATCHED],
            counts: Counts::default(),
        }
    }

    /// Account a sleep that started at `slept_at`. Run before `update` clears the hardware events.
    fn record_sleep<const ROW: usize, const COL: usize>(
        &mut self,
        slept_at: Instant,
        wake: Wake,
        watches: &Watches,
        raw: &Grid<bool, ROW, COL>,
        reported: &Grid<bool, ROW, COL>,
    ) {
        let now = Instant::now();
        let counts = &mut self.counts;
        counts.awake += slept_at - self.woke_at;
        self.woke_at = now;

        let bucket = match wake {
            Wake::Poll => STATS_BUCKETS - 1,
            _ => (0..COL).filter(|&col| watches.drives(col)).count(),
        };
        counts.asleep[bucket] += now - slept_at;
        let down = raw
            .iter()
            .flatten()
            .zip(reported.iter().flatten())
            .filter(|&(&raw, &reported)| raw || reported)
            .count();
        counts.keys_down[down.min(STATS_BUCKETS - 1)] += now - slept_at;

        match wake {
            Wake::Poll => {}
            Wake::Idle => counts.idle_wakes += 1,
            Wake::Port => counts.port_wakes += 1,
            Wake::Deadline => counts.deadline_wakes += 1,
            Wake::Interrupt => {
                let compared = |slot: usize, cc: usize| TIMERS[slot].events_compare(cc).read() != 0;
                // Only keys that read pressed have CC1 armed.
                let mut first_absence = false;
                for (slot, watch) in watches.iter() {
                    if raw[watch.col][watch.row] && compared(slot, 1) {
                        first_absence = true;
                        if watch.state == KeyState::Held {
                            self.absent_since[slot] = Some(now);
                        }
                    }
                }
                if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 {
                    counts.unknown_key_wakes += 1;
                } else if watches
                    .iter()
                    .any(|(slot, w)| w.state == KeyState::Held && compared(slot, 0))
                {
                    counts.release_wakes += 1;
                } else if first_absence {
                    counts.first_absence_wakes += 1;
                } else {
                    counts.spurious_wakes += 1;
                }
            }
        }
    }

    /// Check how long the hardware took from first absence to confirmed release, which should be one
    /// cycle per sample.
    fn record_release(&mut self, slot: usize, now: Instant) {
        let Some(since) = self.absent_since[slot].take() else {
            return;
        };
        let ms = (now - since).as_millis();
        let expected = u64::from(CONFIRMED_ABSENCE - FIRST_ABSENCE);
        if ms.abs_diff(expected) > 3 {
            warn!(
                "ppi: release confirmed {} ms after first absence, expected ~{}",
                ms, expected
            );
        }
        let (min, max) = self.counts.release_ms.unwrap_or((ms, ms));
        self.counts.release_ms = Some((min.min(ms), max.max(ms)));
    }

    fn log_if_due(&mut self) {
        let now = Instant::now();
        if now < self.since + STATS_INTERVAL {
            return;
        }
        let c = &self.counts;
        let ms = |d: &[Duration; STATS_BUCKETS]| d.map(|d| d.as_millis());
        info!(
            "ppi stats over {} ms: awake {} us; asleep ms [idle, 1-4 drive pins, polling] {:?}; keys down ms [0-4, 5+] {:?}",
            (now - self.since).as_millis(),
            c.awake.as_micros(),
            ms(&c.asleep),
            ms(&c.keys_down)
        );
        info!(
            "ppi wakes: idle {}, port {}, deadline {}, first absence {}, release {}, unknown key {}, spurious {}, restart waits {}",
            c.idle_wakes,
            c.port_wakes,
            c.deadline_wakes,
            c.first_absence_wakes,
            c.release_wakes,
            c.unknown_key_wakes,
            c.spurious_wakes,
            c.restart_waits
        );
        let (min, max) = c.release_ms.unwrap_or_default();
        info!(
            "ppi debounce: presses {}, releases {}, press restarts {}, short taps {}, polling entries {}, rtc overruns {}, release after first absence {}-{} ms (expect ~{})",
            c.presses,
            c.releases,
            c.press_restarts,
            c.short_taps,
            c.polling_entries,
            c.rtc_overruns,
            min,
            max,
            CONFIRMED_ABSENCE - FIRST_ABSENCE
        );
        self.since = now;
        self.counts = Counts::default();
    }
}

pub struct PpiMatrix<const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0> {
    /// Held only to own the peripherals; the matrix reaches their registers through `pac`.
    _peripherals: Peripherals,
    rows: [SensePin; ROW],
    cols: [DrivePin; COL],
    reported: Grid<bool, ROW, COL>,
    watches: Watches,
    /// Set while the down keys don't fit the hardware.
    polling: Option<Polling<ROW, COL>>,
    rtc_stopped_at: Instant,
    stats: Stats,
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    PpiMatrix<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(
        rows: [SensePin; ROW],
        cols: [DrivePin; COL],
        peripherals: Peripherals,
        _irq: impl Binding<typelevel::TIMER1, InterruptHandler>
        + Binding<typelevel::TIMER2, InterruptHandler>
        + Binding<typelevel::TIMER3, InterruptHandler>
        + Binding<typelevel::TIMER4, InterruptHandler>
        + Binding<typelevel::EGU1_SWI1, InterruptHandler>,
    ) -> Self {
        for timer in TIMERS {
            timer
                .mode()
                .write(|w| w.set_mode(pac::timer::vals::Mode::LowPowerCounter));
            timer
                .bitmode()
                .write(|w| w.set_bitmode(pac::timer::vals::Bitmode::_32bit));
            timer.cc(0).write_value(CONFIRMED_ABSENCE);
            timer.cc(1).write_value(FIRST_ABSENCE);
            timer.tasks_start().write_value(1);
        }
        // Set the priority before enabling: MPSL owns priorities 0 and 1.
        fn enable<I: Interrupt>() {
            I::set_priority(Priority::P3);
            I::unpend();
            unsafe { I::enable() };
        }
        enable::<typelevel::TIMER1>();
        enable::<typelevel::TIMER2>();
        enable::<typelevel::TIMER3>();
        enable::<typelevel::TIMER4>();
        enable::<typelevel::EGU1_SWI1>();
        let rtc = pac::RTC2;
        rtc.prescaler().write(|w| w.set_prescaler(0));
        rtc.cc(0).write(|w| w.set_compare(1));
        // RTC events reach PPI only when routed.
        rtc.evtenset().write(|w| {
            w.set_compare(0, true);
            w.set_compare(1, true);
        });
        Self {
            _peripherals: peripherals,
            rows,
            cols,
            reported: [[false; ROW]; COL],
            watches: Watches::default(),
            polling: None,
            rtc_stopped_at: Instant::MIN,
            stats: Stats::new(),
        }
    }

    /// Read every key's raw level with the hardware stopped.
    fn scan(&mut self) -> Grid<bool, ROW, COL> {
        let mut raw = [[false; ROW]; COL];
        for (col, levels) in self.cols.iter_mut().zip(raw.iter_mut()) {
            // Let the sense pins discharge through the pull-downs (< 1 µs) from the previous drive pin.
            cortex_m::asm::delay(64);
            col.set_high();
            for (row, level) in self.rows.iter().zip(levels.iter_mut()) {
                *level = row.is_high();
            }
            col.set_low();
        }
        raw
    }

    fn report(&mut self, row: usize, col: usize, pressed: bool) -> KeyboardEvent {
        self.reported[col][row] = pressed;
        if pressed {
            self.stats.counts.presses += 1;
        } else {
            self.stats.counts.releases += 1;
        }
        KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, pressed)
    }

    /// Apply hardware results and the new scan, and choose what to watch next. Returns at most one
    /// transition, so the caller calls again until there is none.
    fn update(&mut self, raw: &Grid<bool, ROW, COL>) -> Option<KeyboardEvent> {
        let now = Instant::now();
        for (slot, watch) in self.watches.iter().collect::<Vec<_, MAX_WATCHED>>() {
            let timer = TIMERS[slot];
            let pressed = raw[watch.col][watch.row];
            match watch.state {
                KeyState::Held if timer.events_compare(0).read() != 0 => {
                    self.watches.0[slot] = None;
                    self.stats.record_release(slot, now);
                    return Some(self.report(watch.row, watch.col, false));
                }
                // A pressed sample restarts the release debounce, as in `DefaultDebouncer`.
                KeyState::Held if pressed => {
                    reset_counter(timer);
                    self.stats.absent_since[slot] = None;
                }
                KeyState::Held => {}
                KeyState::Pending { mut deadline } if pressed => {
                    // A missed edge is a bounce, which restarts the debounce, unless a key on an
                    // unwatched drive pin, which stays HIGH, holds the sense pin high and hides the edge.
                    let masked = (0..COL).any(|col| raw[col][watch.row] && !self.watches.drives(col));
                    if timer.events_compare(1).read() != 0 && !masked {
                        deadline = now + DEBOUNCE_TIME;
                        self.stats.counts.press_restarts += 1;
                    }
                    reset_counter(timer);
                    let confirmed = now >= deadline;
                    let state = if confirmed {
                        KeyState::Held
                    } else {
                        KeyState::Pending { deadline }
                    };
                    self.watches.0[slot] = Some(Watch { state, ..watch });
                    if confirmed {
                        return Some(self.report(watch.row, watch.col, true));
                    }
                }
                // One released sample restarts the press debounce, as in `DefaultDebouncer`.
                KeyState::Pending { .. } => {
                    self.watches.0[slot] = None;
                    self.stats.counts.short_taps += 1;
                }
            }
        }

        let down: Vec<(usize, usize), { MAX_WATCHED + 1 }> = (0..COL)
            .flat_map(|col| (0..ROW).map(move |row| (row, col)))
            .filter(|&(row, col)| raw[col][row] || self.reported[col][row])
            .take(MAX_WATCHED + 1)
            .collect();
        if down.len() > MAX_WATCHED || ppi_channels_needed(&down) > PPI_CHANNELS {
            self.watches = Watches::default();
            if self.polling.is_none() {
                self.stats.counts.polling_entries += 1;
            }
            let polling = self.polling.get_or_insert_with(|| Polling {
                streaks: [[0; ROW]; COL],
                resume: 0,
            });
            let (row, col) = polling.next_transition(raw, &self.reported)?;
            return Some(self.report(row, col, raw[col][row]));
        }
        self.polling = None;
        for &(row, col) in &down {
            if self.watches.contains(row, col) {
                continue;
            }
            let slot = self.watches.0.iter().position(Option::is_none)?;
            reset_counter(TIMERS[slot]);
            self.stats.absent_since[slot] = None;
            let state = if self.reported[col][row] {
                KeyState::Held
            } else {
                KeyState::Pending {
                    deadline: now + DEBOUNCE_TIME,
                }
            };
            self.watches.0[slot] = Some(Watch { row, col, state });
        }
        None
    }

    /// Wire RTC2, GPIOTE and PPI for the watched keys and start the scan.
    fn start_hardware(&mut self, raw: &Grid<bool, ROW, COL>) {
        let watches = self.watches;
        let (drive, sense) = distinct_pins::<MAX_WATCHED>(watches.iter().map(|(_, w)| (w.row, w.col)));
        // Drive pins of unwatched keys stay HIGH, so a new press raises its sense pin.
        for (col, pin) in self.cols.iter_mut().enumerate() {
            if !drive.contains(&col) {
                pin.set_high();
            }
        }

        // GPIOTE channels: drive pins first, then sense pins.
        let gpiote = pac::GPIOTE;
        for (ch, &col) in drive.iter().enumerate() {
            let id = self.cols[col].id;
            gpiote.config(ch).write(|w| {
                w.set_mode(GpioteMode::Task);
                w.set_psel(id % 32);
                w.set_port(id >= 32);
                w.set_polarity(Polarity::None);
                w.set_outinit(Outinit::Low);
            });
        }
        for (i, &row) in sense.iter().enumerate() {
            let id = self.rows[row].id;
            gpiote.config(drive.len() + i).write(|w| {
                w.set_mode(GpioteMode::Event);
                w.set_psel(id % 32);
                w.set_port(id >= 32);
                w.set_polarity(Polarity::LoToHi);
            });
        }

        // A PPI-triggered RTC CLEAR lands one tick late, so a window of `CC1 + 1` ticks keeps the
        // cycle at `CYCLE_TICKS`. The pulse lasts until CC0 = 1, about two ticks.
        let rtc = pac::RTC2;
        rtc.cc(1).write(|w| w.set_compare(CYCLE_TICKS / drive.len() as u32 - 1));
        let egu = pac::EGU1;
        let pulse_end = addr(rtc.events_compare(0));
        let window_end = addr(egu.events_triggered(EGU_WINDOW_END));
        let ppi = pac::PPI;
        let mut next_channel = 0;
        let mut wire = |event: u32, task: u32, fork: u32, group: Option<usize>| {
            let ch = next_channel;
            assert!(ch < PPI_CHANNELS, "PPI matrix wiring would take MPSL's channels");
            next_channel += 1;
            ppi.ch(ch).eep().write_value(event);
            ppi.ch(ch).tep().write_value(task);
            ppi.fork(ch).tep().write_value(fork);
            match group {
                Some(group) => ppi.chg(group).modify(|w| w.set_ch(ch, true)),
                None => ppi.chenset().write(|w| w.set_ch(ch, true)),
            }
        };

        // RTC compares are synchronised from the 32 kHz domain, so the group chain runs on an EGU event
        // instead.
        wire(
            addr(rtc.events_compare(1)),
            addr(egu.tasks_trigger(EGU_WINDOW_END)),
            addr(rtc.tasks_clear()),
            None,
        );
        // Group `g` is active during the window of drive pin `drive[g]`.
        for (g, &col) in drive.iter().enumerate() {
            // Pulse end: drive pin LOW, and one more cycle for each key on it. A sense edge earlier in
            // the window has already cleared the counter.
            let mut counts = watches
                .iter()
                .filter(|(_, w)| w.col == col)
                .map(|(slot, _)| addr(TIMERS[slot].tasks_count()));
            wire(
                pulse_end,
                addr(gpiote.tasks_clr(g)),
                counts.next().unwrap_or(0),
                Some(g),
            );
            while let Some(count) = counts.next() {
                wire(pulse_end, count, counts.next().unwrap_or(0), Some(g));
            }

            // Window end: the next drive pin goes HIGH and its group takes over. A group's channels
            // don't fire on the event that enables them (hardware assumption H1).
            let next = (g + 1) % drive.len();
            if drive.len() == 1 {
                wire(window_end, addr(gpiote.tasks_set(g)), 0, Some(g));
            } else {
                wire(
                    window_end,
                    addr(gpiote.tasks_set(next)),
                    addr(ppi.tasks_chg(next).en()),
                    Some(g),
                );
                wire(window_end, addr(ppi.tasks_chg(g).dis()), 0, Some(g));
            }

            // A sense edge in this window means the key there is present. If no pressed key is
            // expected there, an unwatched key was pressed or a releasing key bounced, so wake.
            for (i, &row) in sense.iter().enumerate() {
                let task = match watches.iter().find(|(_, w)| (w.row, w.col) == (row, col)) {
                    Some((slot, _)) if raw[col][row] => addr(TIMERS[slot].tasks_clear()),
                    _ => addr(egu.tasks_trigger(EGU_UNKNOWN_KEY)),
                };
                wire(addr(gpiote.events_in(drive.len() + i)), task, 0, Some(g));
            }
        }

        // A key that reads pressed wakes on its first absence: a bounce, the start of a release, or another
        // key masking its sense pin. A held key also wakes on its confirmed release.
        WOKEN.store(false, Ordering::Release);
        egu.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
        egu.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
        for (slot, watch) in watches.iter() {
            TIMERS[slot].intenset().write(|w| {
                w.set_compare(0, watch.state == KeyState::Held);
                w.set_compare(1, raw[watch.col][watch.row]);
            });
        }

        ppi.tasks_chg(0).en().write_value(1);
        gpiote.tasks_set(0).write_value(1);
        rtc.tasks_clear().write_value(1);
        rtc.tasks_start().write_value(1);
    }

    /// Stop the scan and give all pins back to GPIO. Counters keep their values.
    fn stop_hardware(&mut self) {
        let rtc = pac::RTC2;
        if rtc.counter().read().counter() > rtc.cc(1).read().compare() + 1 {
            self.stats.counts.rtc_overruns += 1;
            warn!("ppi: RTC2 counter ran past CC1");
        }
        rtc.tasks_stop().write_value(1);
        rtc.tasks_clear().write_value(1);
        self.rtc_stopped_at = Instant::now();
        let ppi = pac::PPI;
        ppi.chenclr().write(|w| w.0 = (1 << PPI_CHANNELS) - 1);
        for g in 0..MAX_WATCHED {
            ppi.chg(g).write(|w| w.0 = 0);
        }
        for ch in 0..GPIOTE_CHANNELS {
            pac::GPIOTE.config(ch).write(|w| w.set_mode(GpioteMode::Disabled));
        }
        pac::EGU1.intenclr().write(|w| w.0 = u32::MAX);
        for timer in TIMERS {
            timer.intenclr().write(|w| w.0 = u32::MAX);
        }
        for col in self.cols.iter_mut() {
            col.set_low();
        }
    }

    /// Sleep until a watched key needs attention, an unwatched sense pin rises, or a press deadline passes.
    async fn sleep(&mut self, raw: &Grid<bool, ROW, COL>) -> Wake {
        if self.polling.is_some() {
            Timer::after(Duration::from_micros(u64::from(crate::MATRIX_SCAN_INTERVAL_US))).await;
            return Wake::Poll;
        }
        if self.watches.iter().next().is_none() {
            self.wait_for_key().await;
            return Wake::Idle;
        }

        let restart_at = self.rtc_stopped_at + RTC_TASK_DELAY;
        if Instant::now() < restart_at {
            self.stats.counts.restart_waits += 1;
        }
        Timer::at(restart_at).await;
        self.start_hardware(raw);

        let woken = poll_fn(|cx| {
            WAKER.register(cx.waker());
            if WOKEN.load(Ordering::Acquire) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // Watched sense pins pulse every cycle, so only unwatched ones can wait on the PORT event.
        let watches = self.watches;
        let mut rows = 0..ROW;
        let new_press = select_array(self.rows.each_mut().map(|pin| {
            let watched = rows.next().is_some_and(|row| watches.senses(row));
            async move {
                if watched {
                    pending().await
                } else {
                    pin.pin.wait_for_high().await
                }
            }
        }));
        let deadline = watches
            .iter()
            .filter_map(|(_, w)| match w.state {
                KeyState::Pending { deadline } => Some(deadline),
                KeyState::Held => None,
            })
            .min();
        let press_deadline = async {
            match deadline {
                Some(deadline) => Timer::at(deadline).await,
                None => pending().await,
            }
        };
        match select3(woken, new_press, press_deadline).await {
            Either3::First(()) => Wake::Interrupt,
            Either3::Second(_) => Wake::Port,
            Either3::Third(()) => Wake::Deadline,
        }
    }
}

/// PPI channels `start_hardware` wires for these keys: one RTC channel, per drive pin a pulse-end
/// channel per two keys and the group chain, and one channel per drive and sense pair.
fn ppi_channels_needed(keys: &[(usize, usize)]) -> usize {
    let (drive, sense) = distinct_pins::<{ MAX_WATCHED + 1 }>(keys.iter().copied());
    let pulse_end: usize = drive
        .iter()
        .map(|&col| (keys.iter().filter(|&&(_, c)| c == col).count() + 1).div_ceil(2))
        .sum();
    let chain = if drive.len() == 1 { 1 } else { 2 * drive.len() };
    1 + pulse_end + chain + drive.len() * sense.len()
}

/// Distinct drive (column) and sense (row) pins of `(row, col)` keys, in first-seen order.
fn distinct_pins<const N: usize>(keys: impl IntoIterator<Item = (usize, usize)>) -> (Vec<usize, N>, Vec<usize, N>) {
    let mut drive = Vec::new();
    let mut sense = Vec::new();
    for (row, col) in keys {
        if !drive.contains(&col) {
            drive.push(col).ok();
        }
        if !sense.contains(&row) {
            sense.push(row).ok();
        }
    }
    (drive, sense)
}

/// Start a new streak. The counter starts at 1, the value after a present cycle.
fn reset_counter(timer: pac::timer::Timer) {
    timer.tasks_clear().write_value(1);
    timer.tasks_count().write_value(1);
    timer.events_compare(0).write_value(0);
    timer.events_compare(1).write_value(0);
}

/// PPI endpoint address of a task or event register.
fn addr<T: Copy, A: pac::common::Access>(reg: pac::common::Reg<T, A>) -> u32 {
    reg.as_ptr() as u32
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize> InputDevice
    for PpiMatrix<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    type Event = KeyboardEvent;

    async fn read_event(&mut self) -> KeyboardEvent {
        loop {
            self.stop_hardware();
            let raw = self.scan();
            let event = self.update(&raw);
            self.stats.log_if_due();
            if let Some(event) = event {
                return event;
            }
            let slept_at = Instant::now();
            let wake = self.sleep(&raw).await;
            self.stats
                .record_sleep(slept_at, wake, &self.watches, &raw, &self.reported);
        }
    }
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize> Runnable
    for PpiMatrix<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let event = self.read_event().await;
            publish_event_async(event).await;
        }
    }
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize> MatrixTrait<ROW, COL>
    for PpiMatrix<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn wait_for_key(&mut self) {
        for col in self.cols.iter_mut() {
            col.set_high();
        }
        select_array(self.rows.each_mut().map(|row| row.pin.wait_for_high())).await;
        for col in self.cols.iter_mut() {
            col.set_low();
        }
    }
}
