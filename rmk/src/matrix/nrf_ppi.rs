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
/// RTC tasks take effect up to ~46 µs late. Waiting this long after STOP keeps a restart from racing it.
const RTC_TASK_DELAY: Duration = Duration::from_micros(62);
/// The matrix logs its stats at the first wake after this much time.
const STATS_INTERVAL: Duration = Duration::from_secs(10);

static WAKER: AtomicWaker = AtomicWaker::new();
static WOKEN: AtomicBool = AtomicBool::new(false);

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

/// A key whose counter runs in the TIMER at the same index of `PpiMatrix::watches`.
#[derive(Clone, Copy)]
struct Watch {
    row: usize,
    col: usize,
    /// The press is reported at this time unless the key reads released first. `None` once reported.
    press_deadline: Option<Instant>,
}

/// Counters for checking the matrix on hardware, logged and reset every `STATS_INTERVAL`.
struct Stats {
    since: Instant,
    /// End of the last sleep, where the matrix started running on the CPU.
    woke_at: Instant,
    awake: Duration,
    /// Time asleep while idle, with 1–4 drive pins in hardware, and while polling.
    asleep: [Duration; MAX_WATCHED + 2],
    /// Time with 0–4 and with 5 or more keys down.
    keys_down: [Duration; MAX_WATCHED + 2],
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
    /// When each held key's first absence woke the CPU.
    absent_since: [Option<Instant>; MAX_WATCHED],
    /// Shortest and longest time from first absence to confirmed release.
    release_ms: Option<(u64, u64)>,
}

impl Stats {
    fn new() -> Self {
        let now = Instant::now();
        Self {
            since: now,
            woke_at: now,
            awake: Duration::from_ticks(0),
            asleep: [Duration::from_ticks(0); MAX_WATCHED + 2],
            keys_down: [Duration::from_ticks(0); MAX_WATCHED + 2],
            idle_wakes: 0,
            port_wakes: 0,
            deadline_wakes: 0,
            first_absence_wakes: 0,
            release_wakes: 0,
            unknown_key_wakes: 0,
            spurious_wakes: 0,
            restart_waits: 0,
            presses: 0,
            releases: 0,
            press_restarts: 0,
            short_taps: 0,
            polling_entries: 0,
            rtc_overruns: 0,
            absent_since: [None; MAX_WATCHED],
            release_ms: None,
        }
    }

    fn log_if_due(&mut self) {
        let now = Instant::now();
        if now < self.since + STATS_INTERVAL {
            return;
        }
        let ms = |d: &[Duration; MAX_WATCHED + 2]| d.map(|d| d.as_millis());
        info!(
            "ppi stats over {} ms: awake {} us; asleep ms [idle, 1-4 drive pins, polling] {:?}; keys down ms [0-4, 5+] {:?}",
            (now - self.since).as_millis(),
            self.awake.as_micros(),
            ms(&self.asleep),
            ms(&self.keys_down)
        );
        info!(
            "ppi wakes: idle {}, port {}, deadline {}, first absence {}, release {}, unknown key {}, spurious {}, restart waits {}",
            self.idle_wakes,
            self.port_wakes,
            self.deadline_wakes,
            self.first_absence_wakes,
            self.release_wakes,
            self.unknown_key_wakes,
            self.spurious_wakes,
            self.restart_waits
        );
        let (min, max) = self.release_ms.unwrap_or((0, 0));
        info!(
            "ppi debounce: presses {}, releases {}, press restarts {}, short taps {}, polling entries {}, rtc overruns {}, release after first absence {}-{} ms (expect ~{})",
            self.presses,
            self.releases,
            self.press_restarts,
            self.short_taps,
            self.polling_entries,
            self.rtc_overruns,
            min,
            max,
            CONFIRMED_ABSENCE - FIRST_ABSENCE
        );
        let absent_since = self.absent_since;
        *self = Self::new();
        self.absent_since = absent_since;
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

pub struct PpiMatrix<const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0> {
    _peripherals: Peripherals,
    rows: [SensePin; ROW],
    cols: [DrivePin; COL],
    reported: [[bool; ROW]; COL],
    watches: [Option<Watch>; MAX_WATCHED],
    /// Set while the down keys don't fit the hardware and the matrix polls instead.
    polling: bool,
    /// Consecutive polled samples that disagree with `reported`.
    streaks: [[u16; ROW]; COL],
    /// Key index where the current polling pass continues.
    poll_resume: usize,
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
            watches: [None; MAX_WATCHED],
            polling: false,
            streaks: [[0; ROW]; COL],
            poll_resume: 0,
            rtc_stopped_at: Instant::MIN,
            stats: Stats::new(),
        }
    }

    /// Read every key's raw level with the hardware stopped.
    fn scan(&mut self) -> [[bool; ROW]; COL] {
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
        match pressed {
            true => self.stats.presses += 1,
            false => self.stats.releases += 1,
        }
        KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, pressed)
    }

    /// Apply hardware results and the new scan, and choose what to watch next. Returns at most one
    /// transition, so the caller calls again until there is none.
    fn update(&mut self, raw: &[[bool; ROW]; COL]) -> Option<KeyboardEvent> {
        let now = Instant::now();
        for (slot, timer) in TIMERS.into_iter().enumerate() {
            let Some(mut watch) = self.watches[slot] else { continue };
            let pressed = raw[watch.col][watch.row];
            match watch.press_deadline {
                None if timer.events_compare(0).read() != 0 => {
                    self.watches[slot] = None;
                    if let Some(since) = self.stats.absent_since[slot].take() {
                        let ms = (now - since).as_millis();
                        let expected = u64::from(CONFIRMED_ABSENCE - FIRST_ABSENCE);
                        if ms + 3 < expected || ms > expected + 3 {
                            warn!(
                                "ppi: release confirmed {} ms after first absence, expected ~{}",
                                ms, expected
                            );
                        }
                        let (min, max) = self.stats.release_ms.unwrap_or((ms, ms));
                        self.stats.release_ms = Some((min.min(ms), max.max(ms)));
                    }
                    return Some(self.report(watch.row, watch.col, false));
                }
                // A pressed sample restarts the release debounce, as in `DefaultDebouncer`.
                None if pressed => {
                    reset_counter(timer);
                    self.stats.absent_since[slot] = None;
                }
                None => {}
                Some(mut deadline) if pressed => {
                    // A missed edge is a bounce, which restarts the debounce, unless a key on an
                    // unwatched drive pin, which stays HIGH, holds the sense pin high and hides the edge.
                    let masked =
                        (0..COL).any(|col| raw[col][watch.row] && !self.watches.iter().flatten().any(|w| w.col == col));
                    if timer.events_compare(1).read() != 0 && !masked {
                        deadline = now + debounce_time();
                        self.stats.press_restarts += 1;
                    }
                    reset_counter(timer);
                    let confirmed = now >= deadline;
                    watch.press_deadline = (!confirmed).then_some(deadline);
                    self.watches[slot] = Some(watch);
                    if confirmed {
                        return Some(self.report(watch.row, watch.col, true));
                    }
                }
                // One released sample restarts the press debounce, as in `DefaultDebouncer`.
                Some(_) => {
                    self.watches[slot] = None;
                    self.stats.short_taps += 1;
                }
            }
        }

        let down: Vec<(usize, usize), { MAX_WATCHED + 1 }> = (0..COL)
            .flat_map(|col| (0..ROW).map(move |row| (row, col)))
            .filter(|&(row, col)| raw[col][row] || self.reported[col][row])
            .take(MAX_WATCHED + 1)
            .collect();
        let polling = down.len() > MAX_WATCHED || ppi_channels_needed(&down) > PPI_CHANNELS;
        self.stats.polling_entries += u32::from(polling && !self.polling);
        self.polling = polling;
        if self.polling {
            self.watches = [None; MAX_WATCHED];
            return self.poll(raw);
        }
        self.streaks = [[0; ROW]; COL];
        self.poll_resume = 0;
        for &(row, col) in &down {
            if self.watches.iter().flatten().any(|w| (w.row, w.col) == (row, col)) {
                continue;
            }
            let slot = self.watches.iter().position(Option::is_none)?;
            reset_counter(TIMERS[slot]);
            self.stats.absent_since[slot] = None;
            let press_deadline = (!self.reported[col][row]).then(|| now + debounce_time());
            self.watches[slot] = Some(Watch {
                row,
                col,
                press_deadline,
            });
        }
        None
    }

    /// Debounce in software with per-key streak counters. Each pass samples every key once, resuming
    /// after the key that returned an event.
    fn poll(&mut self, raw: &[[bool; ROW]; COL]) -> Option<KeyboardEvent> {
        for key in self.poll_resume..ROW * COL {
            let (col, row) = (key / ROW, key % ROW);
            if raw[col][row] == self.reported[col][row] {
                self.streaks[col][row] = 0;
                continue;
            }
            self.streaks[col][row] += 1;
            if self.streaks[col][row] >= DEBOUNCE_THRESHOLD {
                self.streaks[col][row] = 0;
                self.poll_resume = key + 1;
                return Some(self.report(row, col, raw[col][row]));
            }
        }
        self.poll_resume = 0;
        None
    }

    /// Wire RTC2, GPIOTE and PPI for the watched keys and start the scan.
    fn start_hardware(&mut self, raw: &[[bool; ROW]; COL]) {
        let watched = || {
            self.watches
                .iter()
                .enumerate()
                .filter_map(|(slot, w)| Some((slot, (*w)?)))
        };
        let mut drive: Vec<usize, MAX_WATCHED> = Vec::new();
        let mut sense: Vec<usize, MAX_WATCHED> = Vec::new();
        for (_, watch) in watched() {
            if !drive.contains(&watch.col) {
                drive.push(watch.col).ok();
            }
            if !sense.contains(&watch.row) {
                sense.push(watch.row).ok();
            }
        }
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
            let mut counts = watched()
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
                let task = match watched().find(|(_, w)| (w.row, w.col) == (row, col)) {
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
        for (slot, watch) in watched() {
            let timer = TIMERS[slot];
            let pressed = raw[watch.col][watch.row];
            timer.intenset().write(|w| {
                w.set_compare(0, watch.press_deadline.is_none());
                w.set_compare(1, pressed);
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
            self.stats.rtc_overruns += 1;
            warn!("ppi: RTC2 counter ran past CC1");
        }
        pac::RTC2.tasks_stop().write_value(1);
        pac::RTC2.tasks_clear().write_value(1);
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
    async fn sleep(&mut self, raw: &[[bool; ROW]; COL]) {
        let start = Instant::now();
        self.stats.awake += start - self.stats.woke_at;
        let down = (0..COL)
            .flat_map(|col| (0..ROW).map(move |row| (row, col)))
            .filter(|&(row, col)| raw[col][row] || self.reported[col][row])
            .count();
        let drive_pins = (0..COL)
            .filter(|&col| self.watches.iter().flatten().any(|w| w.col == col))
            .count();
        let mode = match (self.polling, drive_pins) {
            (true, _) => MAX_WATCHED + 1,
            (false, 0) => 0,
            (false, n) => n,
        };
        self.sleep_once(raw).await;
        let now = Instant::now();
        self.stats.asleep[mode] += now - start;
        self.stats.keys_down[down.min(MAX_WATCHED + 1)] += now - start;
        self.stats.woke_at = now;
    }

    async fn sleep_once(&mut self, raw: &[[bool; ROW]; COL]) {
        if self.polling {
            Timer::after(Duration::from_micros(u64::from(crate::MATRIX_SCAN_INTERVAL_US))).await;
            return;
        }
        if self.watches.iter().all(Option::is_none) {
            self.wait_for_key().await;
            self.stats.idle_wakes += 1;
            return;
        }

        if Instant::now() < self.rtc_stopped_at + RTC_TASK_DELAY {
            self.stats.restart_waits += 1;
        }
        Timer::at(self.rtc_stopped_at + RTC_TASK_DELAY).await;
        self.start_hardware(raw);
        let deadline = self.watches.iter().flatten().filter_map(|w| w.press_deadline).min();
        let woken = poll_fn(|cx| {
            WAKER.register(cx.waker());
            if WOKEN.load(Ordering::Acquire) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // Watched sense pins pulse every cycle, so only unwatched ones can wait on the PORT event.
        let mut watched = (0..ROW)
            .map(|row| self.watches.iter().flatten().any(|w| w.row == row))
            .collect::<Vec<bool, ROW>>()
            .into_iter();
        let new_press = select_array(self.rows.each_mut().map(|row| {
            let watched = watched.next().unwrap();
            async move {
                match watched {
                    true => pending().await,
                    false => row.pin.wait_for_high().await,
                }
            }
        }));
        let press_deadline = async {
            match deadline {
                Some(deadline) => Timer::at(deadline).await,
                None => pending().await,
            }
        };
        let wake = select3(woken, new_press, press_deadline).await;

        // Classify the wake before `update` clears the events.
        let stats = &mut self.stats;
        match wake {
            Either3::First(()) => {
                let watched = || {
                    self.watches
                        .iter()
                        .enumerate()
                        .filter_map(|(slot, w)| Some((slot, (*w)?)))
                };
                let release =
                    watched().any(|(slot, w)| w.press_deadline.is_none() && TIMERS[slot].events_compare(0).read() != 0);
                let first_absence = watched()
                    .filter(|&(slot, w)| raw[w.col][w.row] && TIMERS[slot].events_compare(1).read() != 0)
                    .inspect(|&(slot, w)| {
                        if w.press_deadline.is_none() {
                            stats.absent_since[slot] = Some(Instant::now());
                        }
                    })
                    .count()
                    > 0;
                if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 {
                    stats.unknown_key_wakes += 1;
                } else if release {
                    stats.release_wakes += 1;
                } else if first_absence {
                    stats.first_absence_wakes += 1;
                } else {
                    stats.spurious_wakes += 1;
                }
            }
            Either3::Second(_) => stats.port_wakes += 1,
            Either3::Third(()) => stats.deadline_wakes += 1,
        }
    }
}

/// PPI channels `start_hardware` wires for these keys: one RTC channel, per drive pin a pulse-end
/// channel per two keys and the group chain, and one channel per drive and sense pair.
fn ppi_channels_needed(keys: &[(usize, usize)]) -> usize {
    let mut drive: Vec<usize, { MAX_WATCHED + 1 }> = Vec::new();
    let mut sense: Vec<usize, { MAX_WATCHED + 1 }> = Vec::new();
    for &(row, col) in keys {
        if !drive.contains(&col) {
            drive.push(col).ok();
        }
        if !sense.contains(&row) {
            sense.push(row).ok();
        }
    }
    let pulse_end: usize = drive
        .iter()
        .map(|&col| (keys.iter().filter(|&&(_, c)| c == col).count() + 1).div_ceil(2))
        .sum();
    let chain = if drive.len() == 1 { 1 } else { 2 * drive.len() };
    1 + pulse_end + chain + drive.len() * sense.len()
}

fn debounce_time() -> Duration {
    Duration::from_millis(u64::from(DEBOUNCE_THRESHOLD))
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
            self.sleep(&raw).await;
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
