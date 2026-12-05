//! nRF52840 col2row matrix that debounces keys in hardware, so the CPU sleeps while keys are held.
//!
//! Terms used throughout:
//! - **Output pin**: a column, driven HIGH to scan it. **Input pin**: a row, with a pull-down.
//! - **Watched key**: a key that is down, so the hardware debounces it. Each watched key has a slot,
//!   and slot `i` counts in `COUNTERS[i]`.
//! - **Cycle**: ~1 ms, one debounce sample per watched key. RTC2 splits it into one **window** per
//!   watched output pin. Each window starts with a short **pulse** on that output pin.
//! - A key is **present** in a cycle if its input pin rises during its output pin's pulse.
//!
//! The PPI routes each present key's input edge to CLEAR on its TIMER, and each pulse end to COUNT.
//! So a TIMER counts the cycles since the key was last present, and its compares wake the CPU on the
//! first absence and on a confirmed release. See `PPI_MATRIX_CONCEPT.md` for the full design.
//!
//! The PPI channels limit which down keys fit: up to 4 keys on 1–2 output pins, keys on 3 output pins
//! only if they use at most 2 input pins, and 4 output pins only if all keys share one input pin. Other
//! combinations fall back to software polling.
//!
//! The matrix owns RTC2, TIMER1–4 and EGU1 through [`Peripherals`]. It also uses GPIOTE channels 0–7, PPI
//! channels 0–16 and PPI groups 0–3, which nothing else in RMK claims.

use core::future::{pending, poll_fn};
use core::iter::once;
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
use crate::debounce::KeyState;
use crate::event::{KeyboardEvent, publish_event_async};
use crate::input_device::InputDevice;
use crate::matrix::MatrixTrait;

mod stats;
use stats::{Stats, Wake};

/// One counter per watched key.
const COUNTERS: [Counter; 4] = [
    Counter(pac::TIMER1),
    Counter(pac::TIMER2),
    Counter(pac::TIMER3),
    Counter(pac::TIMER4),
];
const MAX_WATCHED: usize = COUNTERS.len();

/// Counter value after one cycle without an input edge. A present cycle ends at 1 (CLEAR on the sense
/// edge, then COUNT at pulse end), so `n` absent cycles read `n + 1`.
const FIRST_ABSENCE: u32 = 2;
/// Counter value after `DEBOUNCE_THRESHOLD` cycles without an input edge: the release is confirmed.
const CONFIRMED_ABSENCE: u32 = DEBOUNCE_THRESHOLD as u32 + 1;
const _: () = core::assert!(
    CONFIRMED_ABSENCE > FIRST_ABSENCE,
    "the PPI matrix needs a debounce time of at least 2 ms"
);
/// TIMER compare channel that holds `CONFIRMED_ABSENCE`.
const TIMER_CC_CONFIRMED_ABSENCE: usize = 0;
/// TIMER compare channel that holds `FIRST_ABSENCE`.
const TIMER_CC_FIRST_ABSENCE: usize = 1;
/// TIMER compare channel that CAPTURE copies the count into.
const TIMER_CC_CAPTURE: usize = 2;

/// RTC2 ticks per cycle: 32 ticks of 30.5 µs.
const CYCLE_TICKS: u32 = 32;
/// RTC2 compare channel that ends the pulse, one tick into the window.
const RTC_CC_PULSE_END: usize = 0;
/// RTC2 compare channel that ends the window.
const RTC_CC_WINDOW_END: usize = 1;

/// EGU1 event that hands the PPI loop to the next output pin.
const EGU_NEXT_WINDOW: usize = 0;
/// EGU1 event for an input edge in a window where no watched key explains it.
const EGU_UNKNOWN_KEY: usize = 1;

/// PPI channels 17–31 belong to MPSL and the SoftDevice Controller.
const FREE_PPI_CHANNELS: usize = 17;
const GPIOTE_CHANNELS: usize = 8;
const PPI_GROUPS: usize = 4;
const DEBOUNCE_TIME: Duration = Duration::from_millis(DEBOUNCE_THRESHOLD as u64);

static WAKER: AtomicWaker = AtomicWaker::new();
static WOKEN: AtomicBool = AtomicBool::new(false);

/// Per-key values, indexed `[col][row]`.
type Grid<T, const ROW: usize, const COL: usize> = [[T; ROW]; COL];

pub struct PpiMatrix<const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0> {
    /// Held only to own the peripherals; the matrix reaches their registers through `pac`.
    _peripherals: Peripherals,
    row_pins: [PpiInputPin; ROW],
    col_pins: [PpiOutputPin; COL],
    /// Reported state of each key.
    key_states: Grid<KeyState, ROW, COL>,
    /// When each key started to read differently from its reported state, as in `DefaultDebouncer`.
    /// The hardware keeps this in the counter instead while it debounces a release.
    changed_at: Grid<Option<Instant>, ROW, COL>,
    watches: Watches,
    /// Set while the keys to watch don't fit the hardware, so every key is debounced in software.
    polling: bool,
    clock: WindowClock,
    stats: Stats,
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize> InputDevice
    for PpiMatrix<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    type Event = KeyboardEvent;

    /// Each round reads every key in software, acts on what the hardware counted, and either returns a
    /// debounced transition or starts the PPI loop and sleeps. Each step returns at most one
    /// transition, because reporting one changes which keys are active for the next.
    async fn read_event(&mut self) -> KeyboardEvent {
        loop {
            let key_active = self.scan();
            let now = Instant::now();
            let event = self
                .update_watched(&key_active, now)
                .or_else(|| self.watch_or_poll(&key_active, now));
            self.stats.log_if_due();
            if let Some(event) = event {
                return event;
            }
            let slept_at = Instant::now();
            let wake = self.sleep(&key_active).await;
            self.stats
                .record_sleep(slept_at, wake, &self.watches, &key_active, &self.key_states);
        }
    }
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    PpiMatrix<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(
        row_pins: [PpiInputPin; ROW],
        col_pins: [PpiOutputPin; COL],
        peripherals: Peripherals,
        _irq: impl Binding<typelevel::TIMER1, InterruptHandler>
        + Binding<typelevel::TIMER2, InterruptHandler>
        + Binding<typelevel::TIMER3, InterruptHandler>
        + Binding<typelevel::TIMER4, InterruptHandler>
        + Binding<typelevel::EGU1_SWI1, InterruptHandler>,
    ) -> Self {
        for counter in COUNTERS {
            counter.configure();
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
        Self {
            _peripherals: peripherals,
            row_pins,
            col_pins,
            key_states: [[KeyState::new(); ROW]; COL],
            watches: Watches::default(),
            changed_at: [[None; ROW]; COL],
            polling: false,
            clock: WindowClock::new(),
            stats: Stats::new(),
        }
    }

    /// Read whether each key is active (its input pin reads HIGH), with the PPI loop stopped.
    fn scan(&mut self) -> Grid<bool, ROW, COL> {
        let mut key_active = [[false; ROW]; COL];
        for (col_pin, levels) in self.col_pins.iter_mut().zip(key_active.iter_mut()) {
            // Let the input pins discharge through the pull-downs (< 1 µs) from the previous output pin.
            cortex_m::asm::delay(64);
            // Reading a GPIO takes longer than an input pin needs to rise.
            col_pin.set_high();
            for (row_pin, level) in self.row_pins.iter().zip(levels.iter_mut()) {
                *level = row_pin.is_high();
            }
            col_pin.set_low();
        }
        key_active
    }

    /// Act on what the hardware counted for each watched key, and on its level in the new scan.
    /// Returns at most one transition; the caller runs again for the next one.
    fn update_watched(&mut self, key_active: &Grid<bool, ROW, COL>, now: Instant) -> Option<KeyboardEvent> {
        // The watches the hardware ran with. The loop updates `self.watches`.
        let wired = self.watches;
        for (slot, watch) in wired.iter() {
            let counter = COUNTERS[slot];
            let pressed = key_active[watch.col][watch.row];
            match watch.state {
                // A confirmed release wins over a pressed reading, which then debounces as a new press.
                WatchState::Pressed if counter.confirmed_absence() => {
                    self.watches.slots[slot] = None;
                    self.stats.record_release(slot, now);
                    return Some(self.report(watch.row, watch.col, false));
                }
                // A pressed sample restarts the release debounce, as in `DefaultDebouncer`.
                WatchState::Pressed if pressed => {
                    counter.mark_present();
                    self.stats.record_present(slot);
                }
                WatchState::Pressed => {}
                WatchState::Debouncing if pressed => {
                    let changed_at = &mut self.changed_at[watch.col][watch.row];
                    // A missed edge is a bounce, which restarts the debounce, unless a key on an
                    // unwatched output pin, which stays HIGH, holds the input pin high and hides the edge.
                    let masked = (0..COL).any(|col| key_active[col][watch.row] && !wired.has_col(col));
                    if counter.first_absence() && !masked {
                        *changed_at = Some(now);
                        self.stats.record_press_restart();
                    }
                    counter.mark_present();
                    if changed_at.is_some_and(|at| now - at >= DEBOUNCE_TIME) {
                        self.watches.slots[slot] = Some(Watch {
                            state: WatchState::Pressed,
                            ..watch
                        });
                        return Some(self.report(watch.row, watch.col, true));
                    }
                }
                // One released sample restarts the press debounce, as in `DefaultDebouncer`.
                WatchState::Debouncing => {
                    self.watches.slots[slot] = None;
                    self.changed_at[watch.col][watch.row] = None;
                    self.stats.record_short_tap();
                }
            }
        }
        None
    }

    /// Watch every key that is active or reported pressed, or debounce all keys in software if they
    /// don't fit the hardware. Returns at most one transition, and only while polling.
    fn watch_or_poll(&mut self, key_active: &Grid<bool, ROW, COL>, now: Instant) -> Option<KeyboardEvent> {
        let keys_to_watch: Vec<(usize, usize), { MAX_WATCHED + 1 }> = (0..COL)
            .flat_map(|col| (0..ROW).map(move |row| (row, col)))
            .filter(|&(row, col)| key_active[col][row] || self.key_states[col][row].pressed)
            .take(MAX_WATCHED + 1)
            .collect();

        if keys_to_watch.len() > MAX_WATCHED || ppi_channels_needed(&keys_to_watch) > FREE_PPI_CHANNELS {
            if !self.polling {
                self.polling = true;
                self.stats.record_polling_entry();
                // Take over how long each releasing key has been absent. A cycle is about 1 ms.
                for (slot, watch) in self.watches.iter() {
                    let absent = COUNTERS[slot].absent_cycles();
                    if watch.state == WatchState::Pressed && absent > 0 {
                        self.changed_at[watch.col][watch.row] = Some(now - Duration::from_millis(absent.into()));
                    }
                }
                self.watches = Watches::default();
            }
            for col in 0..COL {
                for row in 0..ROW {
                    let active = key_active[col][row];
                    let changed_at = &mut self.changed_at[col][row];
                    if active == self.key_states[col][row].pressed {
                        *changed_at = None;
                    } else if now - *changed_at.get_or_insert(now) >= DEBOUNCE_TIME {
                        return Some(self.report(row, col, active));
                    }
                }
            }
            return None;
        }

        self.polling = false;
        for &(row, col) in &keys_to_watch {
            if self.watches.contains(row, col) {
                continue;
            }
            // Watches are a subset of the at most `MAX_WATCHED` keys to watch, so a slot is free.
            let slot = self.watches.slots.iter().position(Option::is_none)?;
            self.stats.record_present(slot);
            let state = if self.key_states[col][row].pressed {
                // Hand a release that polling started to the counter.
                let releasing_since = self.changed_at[col][row].take().filter(|_| !key_active[col][row]);
                let absent = releasing_since.map_or(0, |at| (now - at).as_millis());
                COUNTERS[slot].mark_absent_for(absent as u32);
                WatchState::Pressed
            } else {
                COUNTERS[slot].mark_present();
                self.changed_at[col][row].get_or_insert(now);
                WatchState::Debouncing
            };
            self.watches.slots[slot] = Some(Watch { row, col, state });
        }
        None
    }

    fn report(&mut self, row: usize, col: usize, pressed: bool) -> KeyboardEvent {
        self.key_states[col][row].pressed = pressed;
        self.changed_at[col][row] = None;
        self.stats.record_report(pressed);
        KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, pressed)
    }

    /// Sleep until a watched key needs attention, an unwatched input pin rises, or a press deadline passes.
    async fn sleep(&mut self, key_active: &Grid<bool, ROW, COL>) -> Wake {
        for (counter, watch) in COUNTERS.iter().zip(self.watches.slots) {
            if watch.is_none() {
                counter.shutdown();
            }
        }
        if self.polling {
            Timer::after(Duration::from_micros(u64::from(crate::MATRIX_SCAN_INTERVAL_US))).await;
            return Wake::Poll;
        }
        if self.watches.iter().next().is_none() {
            self.wait_for_key().await;
            return Wake::Idle;
        }

        // Stops the PPI loop when this function returns or is cancelled.
        let _run = PpiRun::start(
            &mut self.col_pins,
            &self.row_pins,
            &mut self.clock,
            &mut self.stats,
            &self.watches,
            key_active,
        )
        .await;

        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            if WOKEN.load(Ordering::Acquire) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // Watched input pins pulse every cycle, so only unwatched ones can wait on the PORT event.
        let watches = self.watches;
        let mut rows = 0..ROW;
        let unsensed_rise = select_array(self.row_pins.each_mut().map(|row_pin| {
            let sensed = rows.next().is_some_and(|row| watches.has_row(row));
            async move {
                if sensed {
                    pending().await
                } else {
                    row_pin.pin.wait_for_high().await
                }
            }
        }));
        let deadline = watches
            .iter()
            .filter(|(_, w)| w.state == WatchState::Debouncing)
            .filter_map(|(_, w)| self.changed_at[w.col][w.row])
            .min()
            .map(|at| at + DEBOUNCE_TIME);
        let press_deadline = async {
            match deadline {
                Some(deadline) => Timer::at(deadline).await,
                None => pending().await,
            }
        };
        match select3(interrupt, unsensed_rise, press_deadline).await {
            Either3::First(()) => Wake::Interrupt,
            Either3::Second(_) => Wake::Port,
            Either3::Third(()) => Wake::Deadline,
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
        for col_pin in self.col_pins.iter_mut() {
            col_pin.set_high();
        }
        select_array(self.row_pins.each_mut().map(|row_pin| row_pin.pin.wait_for_high())).await;
        for col_pin in self.col_pins.iter_mut() {
            col_pin.set_low();
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum WatchState {
    /// Active but not reported yet. The press is reported `DEBOUNCE_TIME` after `changed_at` unless the
    /// key reads released first.
    Debouncing,
    /// Reported pressed.
    Pressed,
}

#[derive(Clone, Copy)]
struct Watch {
    row: usize,
    col: usize,
    state: WatchState,
}

/// Keys the hardware debounces. The key in slot `i` counts in `COUNTERS[i]`.
#[derive(Clone, Copy, Default)]
struct Watches {
    slots: [Option<Watch>; MAX_WATCHED],
}

impl Watches {
    fn iter(&self) -> impl Iterator<Item = (usize, Watch)> + '_ {
        self.slots
            .iter()
            .enumerate()
            .filter_map(|(slot, w)| Some((slot, (*w)?)))
    }

    fn contains(&self, row: usize, col: usize) -> bool {
        self.iter().any(|(_, w)| (w.row, w.col) == (row, col))
    }

    fn has_col(&self, col: usize) -> bool {
        self.iter().any(|(_, w)| w.col == col)
    }

    fn has_row(&self, row: usize) -> bool {
        self.iter().any(|(_, w)| w.row == row)
    }
}

/// The PPI loop while it runs. Dropping it stops the loop and gives all pins back to GPIO, also when the
/// future waiting on it is cancelled. Counters keep their values.
struct PpiRun<'a, const COL: usize> {
    col_pins: &'a mut [PpiOutputPin; COL],
    clock: &'a mut WindowClock,
    stats: &'a mut Stats,
}

impl<'a, const COL: usize> PpiRun<'a, COL> {
    /// Wire RTC2, GPIOTE and PPI for the watched keys and start the loop.
    async fn start<const ROW: usize>(
        col_pins: &'a mut [PpiOutputPin; COL],
        row_pins: &[PpiInputPin; ROW],
        clock: &'a mut WindowClock,
        stats: &'a mut Stats,
        watches: &Watches,
        key_active: &Grid<bool, ROW, COL>,
    ) -> Self {
        // From here on, dropping `run` undoes everything below.
        let run = Self {
            col_pins,
            clock,
            stats,
        };
        let (driven_cols, sensed_rows) = distinct_pins::<MAX_WATCHED>(watches.iter().map(|(_, w)| (w.row, w.col)));
        // Output pins of unwatched keys stay HIGH, so a new press raises its input pin.
        for (col, pin) in run.col_pins.iter_mut().enumerate() {
            if !driven_cols.contains(&col) {
                pin.set_high();
            }
        }
        // GPIOTE channels: driven columns first, then sensed rows.
        for (ch, &col) in driven_cols.iter().enumerate() {
            run.col_pins[col].attach_gpiote(ch);
        }
        for (i, &row) in sensed_rows.iter().enumerate() {
            row_pins[row].attach_gpiote(driven_cols.len() + i);
        }

        run.clock.set_windows(driven_cols.len());
        wire_ppi(&driven_cols, &sensed_rows, watches, key_active);
        arm_wakes(watches, key_active);

        // The first window starts now: its group is enabled and its output pin goes HIGH.
        pac::PPI.tasks_chg(0).en().write_value(1);
        pac::GPIOTE.tasks_set(0).write_value(1);
        // If the clock has to settle first, this first pulse runs longer, which a present key survives.
        let waited = run.clock.start().await;
        run.stats.record_restart(waited);
        run
    }
}

impl<const COL: usize> Drop for PpiRun<'_, COL> {
    fn drop(&mut self) {
        self.stats.check_rtc();
        self.clock.stop();
        let ppi = pac::PPI;
        ppi.chenclr().write(|w| w.0 = (1 << FREE_PPI_CHANNELS) - 1);
        for g in 0..PPI_GROUPS {
            ppi.chg(g).write(|w| w.0 = 0);
        }
        for ch in 0..GPIOTE_CHANNELS {
            pac::GPIOTE.config(ch).write(|w| w.set_mode(GpioteMode::Disabled));
        }
        pac::EGU1.intenclr().write(|w| w.0 = u32::MAX);
        for counter in COUNTERS {
            counter.disarm();
        }
        for col_pin in self.col_pins.iter_mut() {
            col_pin.set_low();
        }
    }
}

/// PPI channels `wire_ppi` uses for these keys: one for the window end, per driven column a
/// pulse-end channel per two tasks and the group chain, and one per driven column and sensed row.
fn ppi_channels_needed(keys: &[(usize, usize)]) -> usize {
    let (driven_cols, sensed_rows) = distinct_pins::<{ MAX_WATCHED + 1 }>(keys.iter().copied());
    let pulse_end: usize = driven_cols
        .iter()
        .map(|&col| (keys.iter().filter(|&&(_, c)| c == col).count() + 1).div_ceil(2))
        .sum();
    let chain = if driven_cols.len() == 1 {
        1
    } else {
        2 * driven_cols.len()
    };
    1 + pulse_end + chain + driven_cols.len() * sensed_rows.len()
}

/// Distinct columns and rows of `(row, col)` keys, in first-seen order.
fn distinct_pins<const N: usize>(keys: impl IntoIterator<Item = (usize, usize)>) -> (Vec<usize, N>, Vec<usize, N>) {
    let mut cols = Vec::new();
    let mut rows = Vec::new();
    for (row, col) in keys {
        if !cols.contains(&col) {
            cols.push(col).ok();
        }
        if !rows.contains(&row) {
            rows.push(row).ok();
        }
    }
    (cols, rows)
}

/// Wire the PPI loop for the watched keys. `driven_cols[g]` uses GPIOTE channel `g` and PPI group `g`, which
/// is enabled only during its window. Sensed row `sensed_rows[i]` uses GPIOTE channel
/// `driven_cols.len() + i`.
///
/// - RTC2 window end → EGU1 next-window event and RTC2 CLEAR. Always enabled.
/// - EGU1 next-window event → the active group sets the next column HIGH, enables the next group and
///   disables itself.
/// - RTC2 pulse end → output pin LOW, and COUNT on every watched key in the column.
/// - Sense edge → CLEAR on the counter of the key at that column and row, or the EGU1 unknown-key wake.
fn wire_ppi<const ROW: usize, const COL: usize>(
    driven_cols: &[usize],
    sensed_rows: &[usize],
    watches: &Watches,
    key_active: &Grid<bool, ROW, COL>,
) {
    let (rtc, egu, gpiote, ppi) = (pac::RTC2, pac::EGU1, pac::GPIOTE, pac::PPI);
    let mut next_channel = 0;
    // Connect `event` to one or two tasks on the next PPI channel, in `group` or always enabled.
    let mut wire = |event: u32, tasks: &[u32], group: Option<usize>| {
        let ch = next_channel;
        assert!(ch < FREE_PPI_CHANNELS, "PPI matrix wiring would take MPSL's channels");
        next_channel += 1;
        ppi.ch(ch).eep().write_value(event);
        ppi.ch(ch).tep().write_value(tasks[0]);
        ppi.fork(ch).tep().write_value(tasks.get(1).copied().unwrap_or(0));
        match group {
            Some(group) => ppi.chg(group).modify(|w| w.set_ch(ch, true)),
            None => ppi.chenset().write(|w| w.set_ch(ch, true)),
        }
    };

    // RTC compares are synchronised from the 32 kHz domain, so the group chain runs on an EGU event
    // instead.
    wire(
        addr(rtc.events_compare(RTC_CC_WINDOW_END)),
        &[addr(egu.tasks_trigger(EGU_NEXT_WINDOW)), addr(rtc.tasks_clear())],
        None,
    );
    let pulse_end = addr(rtc.events_compare(RTC_CC_PULSE_END));
    let next_window = addr(egu.events_triggered(EGU_NEXT_WINDOW));
    for (g, &col) in driven_cols.iter().enumerate() {
        // A input edge earlier in the window has already cleared the counter, so COUNT leaves it at 1 for
        // a present key.
        let pulse_end_tasks: Vec<u32, { MAX_WATCHED + 1 }> = once(addr(gpiote.tasks_clr(g)))
            .chain(
                watches
                    .iter()
                    .filter(|(_, w)| w.col == col)
                    .map(|(slot, _)| COUNTERS[slot].count_task()),
            )
            .collect();
        for tasks in pulse_end_tasks.chunks(2) {
            wire(pulse_end, tasks, Some(g));
        }

        // A group's channels don't fire on the event that enables them (hardware assumption H1).
        if driven_cols.len() == 1 {
            wire(next_window, &[addr(gpiote.tasks_set(g))], Some(g));
        } else {
            let next = (g + 1) % driven_cols.len();
            wire(
                next_window,
                &[addr(gpiote.tasks_set(next)), addr(ppi.tasks_chg(next).en())],
                Some(g),
            );
            wire(next_window, &[addr(ppi.tasks_chg(g).dis())], Some(g));
        }

        // If no watched key that reads pressed explains the edge, an unwatched key was pressed or a
        // releasing key bounced, so wake.
        for (i, &row) in sensed_rows.iter().enumerate() {
            let task = match watches.iter().find(|(_, w)| (w.row, w.col) == (row, col)) {
                Some((slot, _)) if key_active[col][row] => COUNTERS[slot].clear_task(),
                _ => addr(egu.tasks_trigger(EGU_UNKNOWN_KEY)),
            };
            wire(addr(gpiote.events_in(driven_cols.len() + i)), &[task], Some(g));
        }
    }
}

/// Enable the interrupts that wake the CPU. A key that reads pressed wakes on its first absence: a
/// bounce, the start of a release, or another key masking its input pin. A held key also wakes on its
/// confirmed release. Any unexplained input edge wakes through EGU1.
fn arm_wakes<const ROW: usize, const COL: usize>(watches: &Watches, key_active: &Grid<bool, ROW, COL>) {
    WOKEN.store(false, Ordering::Release);
    let egu = pac::EGU1;
    egu.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
    egu.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
    for (slot, watch) in watches.iter() {
        COUNTERS[slot].arm(key_active[watch.col][watch.row], watch.state == WatchState::Pressed);
    }
}

/// A watched key's TIMER in low-power counter mode. Its value is 1 after a cycle in which the key was
/// present, and `n + 1` after `n` cycles without it.
#[derive(Clone, Copy)]
struct Counter(pac::timer::Timer);

impl Counter {
    fn configure(self) {
        let timer = self.0;
        timer
            .mode()
            .write(|w| w.set_mode(pac::timer::vals::Mode::LowPowerCounter));
        timer
            .bitmode()
            .write(|w| w.set_bitmode(pac::timer::vals::Bitmode::_32bit));
        timer.cc(TIMER_CC_CONFIRMED_ABSENCE).write_value(CONFIRMED_ABSENCE);
        timer.cc(TIMER_CC_FIRST_ABSENCE).write_value(FIRST_ABSENCE);
    }

    /// Start a new streak at 1, the value after a present cycle.
    fn mark_present(self) {
        self.mark_absent_for(0);
    }

    /// Set the count as if the key had been absent for `cycles` cycles since it was last present.
    fn mark_absent_for(self, cycles: u32) {
        let timer = self.0;
        // COUNT only works on a started timer, and the counter may have been shut down.
        timer.tasks_start().write_value(1);
        timer.tasks_clear().write_value(1);
        for _ in 0..=cycles {
            timer.tasks_count().write_value(1);
        }
        timer.events_compare(TIMER_CC_CONFIRMED_ABSENCE).write_value(0);
        timer.events_compare(TIMER_CC_FIRST_ABSENCE).write_value(0);
    }

    /// Cycles the key has been absent since it was last present.
    fn absent_cycles(self) -> u32 {
        self.0.tasks_capture(TIMER_CC_CAPTURE).write_value(1);
        self.0.cc(TIMER_CC_CAPTURE).read().saturating_sub(1)
    }

    /// Power the counter down while no key uses it. A started TIMER draws current even in low-power
    /// counter mode while nothing counts. STOP isn't enough: a stopped TIMER keeps drawing current (nRF52
    /// anomaly 78). SHUTDOWN keeps the mode and compare values.
    fn shutdown(self) {
        self.0.tasks_shutdown().write_value(1);
    }

    /// The key missed a cycle since the last restart.
    fn first_absence(self) -> bool {
        self.0.events_compare(TIMER_CC_FIRST_ABSENCE).read() != 0
    }

    /// The key missed `DEBOUNCE_THRESHOLD` cycles in a row: its release is confirmed.
    fn confirmed_absence(self) -> bool {
        self.0.events_compare(TIMER_CC_CONFIRMED_ABSENCE).read() != 0
    }

    fn arm(self, wake_on_first_absence: bool, wake_on_confirmed_absence: bool) {
        self.0.intenset().write(|w| {
            w.set_compare(TIMER_CC_FIRST_ABSENCE, wake_on_first_absence);
            w.set_compare(TIMER_CC_CONFIRMED_ABSENCE, wake_on_confirmed_absence);
        });
    }

    fn disarm(self) {
        self.0.intenclr().write(|w| w.0 = u32::MAX);
    }

    fn count_task(self) -> u32 {
        addr(self.0.tasks_count())
    }

    fn clear_task(self) -> u32 {
        addr(self.0.tasks_clear())
    }
}

/// RTC2, which times the windows. Its tasks take effect up to ~46 µs late, so a START right after a STOP
/// can race it. `start` waits until the last STOP has settled.
struct WindowClock {
    stopped_at: Instant,
}

impl WindowClock {
    /// Two RTC ticks, which covers the ~46 µs worst case.
    const TASK_DELAY: Duration = Duration::from_micros(62);

    fn new() -> Self {
        let rtc = pac::RTC2;
        rtc.prescaler().write(|w| w.set_prescaler(0));
        rtc.cc(RTC_CC_PULSE_END).write(|w| w.set_compare(1));
        // RTC events reach PPI only when routed.
        rtc.evtenset().write(|w| {
            w.set_compare(RTC_CC_PULSE_END, true);
            w.set_compare(RTC_CC_WINDOW_END, true);
        });
        Self {
            stopped_at: Instant::MIN,
        }
    }

    /// Split each cycle into `count` windows. A PPI-triggered RTC CLEAR lands one tick late, so a window
    /// of `CC + 1` ticks keeps the cycle at about `CYCLE_TICKS` (30 ticks for 3 windows).
    fn set_windows(&self, count: usize) {
        let window_ticks = CYCLE_TICKS / count as u32;
        pac::RTC2.cc(RTC_CC_WINDOW_END).write(|w| w.set_compare(window_ticks - 1));
    }

    fn stop(&mut self) {
        pac::RTC2.tasks_stop().write_value(1);
        pac::RTC2.tasks_clear().write_value(1);
        self.stopped_at = Instant::now();
    }

    /// Start counting from 0. Returns whether it had to wait for the last STOP to settle.
    async fn start(&self) -> bool {
        let settled_at = self.stopped_at + Self::TASK_DELAY;
        let waited = Instant::now() < settled_at;
        Timer::at(settled_at).await;
        pac::RTC2.tasks_clear().write_value(1);
        pac::RTC2.tasks_start().write_value(1);
        waited
    }
}

/// PPI endpoint address of a task or event register.
fn addr<T: Copy, A: pac::common::Access>(reg: pac::common::Reg<T, A>) -> u32 {
    reg.as_ptr() as u32
}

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

/// Matrix input pin, with the pin number GPIOTE needs.
pub struct PpiInputPin {
    pin: Input<'static, Async>,
    id: u8,
}

impl PpiInputPin {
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

    /// Hand the pin to GPIOTE channel `ch`, which raises its IN event on a rising edge.
    fn attach_gpiote(&self, ch: usize) {
        pac::GPIOTE.config(ch).write(|w| {
            w.set_mode(GpioteMode::Event);
            w.set_psel(self.id % 32);
            w.set_port(self.id >= 32);
            w.set_polarity(Polarity::LoToHi);
        });
    }
}

/// Matrix output pin, with the pin number GPIOTE needs.
pub struct PpiOutputPin {
    pin: Output<'static>,
    id: u8,
}

impl PpiOutputPin {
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

    /// Hand the pin to GPIOTE channel `ch`, starting LOW, so PPI can drive it with SET and CLR.
    fn attach_gpiote(&self, ch: usize) {
        pac::GPIOTE.config(ch).write(|w| {
            w.set_mode(GpioteMode::Task);
            w.set_psel(self.id % 32);
            w.set_port(self.id >= 32);
            w.set_polarity(Polarity::None);
            w.set_outinit(Outinit::Low);
        });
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
