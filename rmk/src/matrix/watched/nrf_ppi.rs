//! nRF52840 [`WatchedMatrixDriver`] for col2row matrices that samples the watched keys with PPI, so the CPU
//! sleeps while keys are held.
//!
//! Terms used throughout:
//! - **Output pin**: a column, driven HIGH to scan it. **Input pin**: a row, with a pull-down.
//! - **Slot**: the index of a watched key. Slot `i` counts in `COUNTERS[i]`.
//! - **Cycle**: ~1 ms, one sample per watched key. RTC2 splits it into one **window** per watched
//!   output pin. Each window starts with a short **pulse** on that output pin.
//! - A key is **present** in a cycle if its input pin rises during its output pin's pulse.
//!
//! The PPI routes each present key's input edge to CLEAR on its TIMER, and each pulse end to COUNT.
//! So a TIMER counts the cycles since the key was last present, and its compares wake the CPU on the
//! first absence and on a confirmed release. See `PPI_MATRIX_CONCEPT.md` for the full design.
//!
//! The PPI channels limit which keys fit: up to 4 keys on 1–2 output pins, keys on 3 output pins only if
//! they use at most 2 input pins, and 4 output pins only if all keys share one input pin.
//!
//! The driver owns RTC2, TIMER1–4 and EGU1 through [`PpiPeripherals`]. It also uses GPIOTE channels 0–7,
//! PPI channels 0–16 and PPI groups 0–3, which nothing else in RMK claims.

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

use super::{DEBOUNCE_TIME, KeyState, KeyWatcher, Sample, WatchedMatrixDriver};
use crate::DEBOUNCE_THRESHOLD;
use crate::event::KeyPos;

mod stats;
use stats::{Stats, Wake};

/// One counter per watched key.
const COUNTERS: [Counter; 4] = [
    Counter(pac::TIMER1),
    Counter(pac::TIMER2),
    Counter(pac::TIMER3),
    Counter(pac::TIMER4),
];
const MAX_SLOTS: usize = COUNTERS.len();

/// Counter value after one cycle without an input edge. A present cycle ends at 1 (CLEAR on the input
/// edge, then COUNT at pulse end), so `n` absent cycles read `n + 1`.
const FIRST_ABSENCE_COUNT: u32 = 2;
/// Counter value after `DEBOUNCE_THRESHOLD` cycles without an input edge: the release is confirmed.
const CONFIRMED_ABSENCE_COUNT: u32 = DEBOUNCE_THRESHOLD as u32 + 1;
const _: () = core::assert!(
    CONFIRMED_ABSENCE_COUNT > FIRST_ABSENCE_COUNT,
    "the PPI matrix needs a debounce time of at least 2 ms"
);
/// TIMER compare channel that holds `CONFIRMED_ABSENCE_COUNT`.
const TIMER_CC_CONFIRMED_ABSENCE: usize = 0;
/// TIMER compare channel that holds `FIRST_ABSENCE_COUNT`.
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

static WAKER: AtomicWaker = AtomicWaker::new();
static WOKEN: AtomicBool = AtomicBool::new(false);

/// A key the PPI loop watches, with a copy of its debounce state. Slot `i` is `slots[i]`.
#[derive(Clone, Copy)]
struct Slot {
    pos: KeyPos,
    pressed: bool,
    active: bool,
    changed_at: Option<Instant>,
}

pub struct PpiMatrixDriver<const ROW: usize, const COL: usize> {
    /// Held only to own the peripherals; the driver reaches their registers through `pac`.
    _peripherals: PpiPeripherals,
    row_pins: [PpiInputPin; ROW],
    col_pins: [PpiOutputPin; COL],
    clock: WindowClock,
    stats: Stats,
}

impl<const ROW: usize, const COL: usize> PpiMatrixDriver<ROW, COL> {
    pub fn new(
        row_pins: [PpiInputPin; ROW],
        col_pins: [PpiOutputPin; COL],
        peripherals: PpiPeripherals,
        _irq: impl Binding<typelevel::TIMER1, PpiInterruptHandler>
        + Binding<typelevel::TIMER2, PpiInterruptHandler>
        + Binding<typelevel::TIMER3, PpiInterruptHandler>
        + Binding<typelevel::TIMER4, PpiInterruptHandler>
        + Binding<typelevel::EGU1_SWI1, PpiInterruptHandler>,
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
            clock: WindowClock::new(),
            stats: Stats::new(),
        }
    }
}

impl<const ROW: usize, const COL: usize> WatchedMatrixDriver<ROW, COL> for PpiMatrixDriver<ROW, COL> {
    type KeyWatcher<'a> = PpiKeyWatcher<'a, ROW, COL>;

    fn read_col(&mut self, col: usize) -> [bool; ROW] {
        // Let the input pins discharge through the pull-downs (< 1 µs) from the previous output pin.
        cortex_m::asm::delay(64);
        // Reading a GPIO takes longer than an input pin needs to rise.
        self.col_pins[col].set_high();
        let key_active = self.row_pins.each_ref().map(PpiInputPin::is_high);
        self.col_pins[col].set_low();
        key_active
    }

    async fn wait_for_any_key(&mut self) {
        for counter in COUNTERS {
            counter.shutdown();
        }
        for col_pin in self.col_pins.iter_mut() {
            col_pin.set_high();
        }
        select_array(self.row_pins.each_mut().map(|row_pin| row_pin.pin.wait_for_high())).await;
        for col_pin in self.col_pins.iter_mut() {
            col_pin.set_low();
        }
    }

    fn key_watcher(&mut self) -> PpiKeyWatcher<'_, ROW, COL> {
        PpiKeyWatcher {
            driver: self,
            slots: Vec::new(),
            gpiote: Vec::new(),
            wired: false,
        }
    }
}

/// Keys to watch with the PPI loop. While `watch` runs, dropping it stops the loop and gives all pins back
/// to GPIO, also when the future waiting on it is cancelled.
pub struct PpiKeyWatcher<'a, const ROW: usize, const COL: usize> {
    driver: &'a mut PpiMatrixDriver<ROW, COL>,
    slots: Vec<Slot, MAX_SLOTS>,
    /// The GPIOTE channels that control the slots' pins while the PPI loop is wired.
    gpiote: Vec<GpioteChannel, GPIOTE_CHANNELS>,
    /// Set while the PPI loop is wired, until `stop` undoes the wiring.
    wired: bool,
}

impl<const ROW: usize, const COL: usize> KeyWatcher for PpiKeyWatcher<'_, ROW, COL> {
    fn add(&mut self, pos: KeyPos, key: &KeyState) -> bool {
        let slot = Slot {
            pos,
            pressed: key.pressed,
            active: key.active,
            changed_at: key.changed_at,
        };
        if self.slots.push(slot).is_err() {
            return false;
        }
        let mut channels = PpiChannels::dry_run();
        wire_ppi(&mut channels, &self.slots, &SlotPins::of(&self.slots));
        if channels.used > FREE_PPI_CHANNELS {
            self.slots.pop();
            return false;
        }
        true
    }

    async fn watch(mut self) -> impl IntoIterator<Item = Sample> {
        let now = Instant::now();
        for (counter, key) in COUNTERS.iter().zip(self.slots.iter()) {
            // A release debounce continues where it left off; a press debounce starts at "present".
            let absent = key.changed_at.filter(|_| key.pressed).map_or(0, |at| (now - at).as_millis());
            counter.load_absent_cycles(absent as u32);
        }
        for counter in &COUNTERS[self.slots.len()..] {
            counter.shutdown();
        }

        // From here on, dropping the key watcher undoes everything below.
        self.wired = true;
        let pins = SlotPins::of(&self.slots);
        let driver = &mut *self.driver;
        // Output pins of unwatched keys stay HIGH, so a new press raises its input pin.
        for (col, pin) in driver.col_pins.iter_mut().enumerate() {
            if !pins.outputs.contains(&col) {
                pin.set_high();
            }
        }
        for (g, &col) in pins.outputs.iter().enumerate() {
            self.gpiote.push(driver.col_pins[col].attach_gpiote(g)).ok();
        }
        for (i, &row) in pins.inputs.iter().enumerate() {
            self.gpiote.push(driver.row_pins[row].attach_gpiote(pins.input_channel(i))).ok();
        }
        driver.clock.set_window_count(pins.outputs.len());
        wire_ppi(&mut PpiChannels::live(), &self.slots, &pins);
        enable_wake_interrupts(&self.slots);

        // Start the first window by hand; the PPI loop starts every later one. Enable PPI group 0, which
        // holds the channels of the first output pin, and drive that pin HIGH through its GPIOTE channel 0
        // to start the pulse. If the clock has to settle first, this pulse runs longer, which a present
        // key survives.
        pac::PPI.tasks_chg(0).en().write_value(1);
        pac::GPIOTE.tasks_set(0).write_value(1);
        let waited = self.driver.clock.start().await;
        self.driver.stats.record_restart(waited);

        let slept_at = Instant::now();
        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            if WOKEN.load(Ordering::Acquire) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // Watched input pins pulse every cycle, so only the others can wait on the PORT event.
        let mut rows = 0..ROW;
        let unwatched_row_rise = select_array(self.driver.row_pins.each_mut().map(|row_pin| {
            let watched = rows.next().is_some_and(|row| pins.inputs.contains(&row));
            async move {
                if watched {
                    pending().await
                } else {
                    row_pin.pin.wait_for_high().await
                }
            }
        }));
        // The hardware sees bounces but can't time a steady press, so wake when the earliest press
        // debounce ends.
        let press_debounce_end = self
            .slots
            .iter()
            .filter(|key| !key.pressed)
            .filter_map(|key| key.changed_at)
            .min()
            .map(|at| at + DEBOUNCE_TIME);
        let deadline = async {
            match press_debounce_end {
                Some(at) => Timer::at(at).await,
                None => pending().await,
            }
        };
        let wake = match select3(interrupt, unwatched_row_rise, deadline).await {
            Either3::First(()) => Wake::Interrupt,
            Either3::Second(_) => Wake::Port,
            Either3::Third(()) => Wake::Deadline,
        };
        self.driver.stats.check_rtc();
        self.unwire();
        self.driver
            .stats
            .record_sleep(slept_at, wake, &self.slots, pins.outputs.len());

        // Read the counters back. With only the unwatched output pins HIGH, an input pin that reads high
        // is held by an unwatched key, which hides the edges of the watched keys on it.
        for (col, pin) in self.driver.col_pins.iter_mut().enumerate() {
            if !pins.outputs.contains(&col) {
                pin.set_high();
            }
        }
        let now = Instant::now();
        for (counter, key) in COUNTERS.iter().zip(self.slots.iter_mut()) {
            if key.pressed {
                // A cycle is about 1 ms.
                let absent = counter.absent_cycles();
                key.changed_at = (absent > 0).then(|| now - Duration::from_millis(absent.into()));
            } else {
                // A missed edge is a bounce, which restarts the press debounce, unless the input pin is
                // masked.
                let masked = self.driver.row_pins[key.pos.row as usize].is_high();
                if counter.hit_first_absence() && !masked {
                    key.changed_at = Some(now);
                    self.driver.stats.record_press_restart();
                }
            }
        }
        for pin in self.driver.col_pins.iter_mut() {
            pin.set_low();
        }
        self.driver.stats.log_if_due();
        self.slots
            .iter()
            .map(|slot| Sample {
                pos: slot.pos,
                changed_at: slot.changed_at,
            })
            .collect::<Vec<Sample, MAX_SLOTS>>()
    }
}

impl<const ROW: usize, const COL: usize> PpiKeyWatcher<'_, ROW, COL> {
    /// Stop the PPI loop and undo the wiring. Counters keep their values.
    fn unwire(&mut self) {
        if !core::mem::replace(&mut self.wired, false) {
            return;
        }
        self.driver.clock.stop();
        let ppi = pac::PPI;
        ppi.chenclr().write(|w| w.0 = (1 << FREE_PPI_CHANNELS) - 1);
        for g in 0..PPI_GROUPS {
            ppi.chg(g).write(|w| w.0 = 0);
        }
        self.gpiote.clear();
        pac::EGU1.intenclr().write(|w| w.0 = u32::MAX);
        for counter in COUNTERS {
            counter.disarm();
        }
        for col_pin in self.driver.col_pins.iter_mut() {
            col_pin.set_low();
        }
    }
}

impl<const ROW: usize, const COL: usize> Drop for PpiKeyWatcher<'_, ROW, COL> {
    fn drop(&mut self) {
        self.unwire();
    }
}

/// The indices of the output and input pins the slots use, in first-seen order. Output pin `outputs[g]`
/// uses GPIOTE channel `g` and PPI group `g`; input pin `inputs[i]` uses GPIOTE channel
/// `outputs.len() + i`.
struct SlotPins {
    outputs: Vec<usize, MAX_SLOTS>,
    inputs: Vec<usize, MAX_SLOTS>,
}

impl SlotPins {
    fn of(slots: &[Slot]) -> Self {
        let mut pins = Self {
            outputs: Vec::new(),
            inputs: Vec::new(),
        };
        for key in slots {
            let (row, col) = (key.pos.row as usize, key.pos.col as usize);
            if !pins.outputs.contains(&col) {
                pins.outputs.push(col).ok();
            }
            if !pins.inputs.contains(&row) {
                pins.inputs.push(row).ok();
            }
        }
        pins
    }

    fn input_channel(&self, i: usize) -> usize {
        self.outputs.len() + i
    }
}

/// A PPI event endpoint: the address of an event register.
#[derive(Clone, Copy)]
struct PpiEvent(u32);

impl PpiEvent {
    fn of<T: Copy, A: pac::common::Access>(reg: pac::common::Reg<T, A>) -> Self {
        Self(reg.as_ptr() as u32)
    }
}

/// A PPI task endpoint: the address of a task register.
#[derive(Clone, Copy)]
struct PpiTask(u32);

impl PpiTask {
    fn of<T: Copy, A: pac::common::Access>(reg: pac::common::Reg<T, A>) -> Self {
        Self(reg.as_ptr() as u32)
    }
}

/// Hands out PPI channels from 0. A counting allocator writes nothing, which tells `add` how many
/// channels the same wiring takes, so wiring never runs out.
struct PpiChannels {
    used: usize,
    write: bool,
}

impl PpiChannels {
    fn dry_run() -> Self {
        Self { used: 0, write: false }
    }

    fn live() -> Self {
        Self { used: 0, write: true }
    }

    /// Connect `event` to one task, or two through the channel's fork, in `group` or always enabled.
    fn connect(&mut self, event: PpiEvent, tasks: &[PpiTask], group: Option<usize>) {
        let ch = self.used;
        self.used += 1;
        if !self.write {
            return;
        }
        let ppi = pac::PPI;
        ppi.ch(ch).eep().write_value(event.0);
        ppi.ch(ch).tep().write_value(tasks[0].0);
        ppi.fork(ch).tep().write_value(tasks.get(1).map_or(0, |task| task.0));
        match group {
            Some(group) => ppi.chg(group).modify(|w| w.set_ch(ch, true)),
            None => ppi.chenset().write(|w| w.set_ch(ch, true)),
        }
    }
}

/// Wire the PPI loop for the watched keys. Each output pin's channels sit in its PPI group, which is
/// enabled only during its window.
fn wire_ppi(channels: &mut PpiChannels, slots: &[Slot], pins: &SlotPins) {
    let (rtc, egu, gpiote, ppi) = (pac::RTC2, pac::EGU1, pac::GPIOTE, pac::PPI);
    let window_end = PpiEvent::of(rtc.events_compare(RTC_CC_WINDOW_END));
    let pulse_end = PpiEvent::of(rtc.events_compare(RTC_CC_PULSE_END));
    let next_window = PpiEvent::of(egu.events_triggered(EGU_NEXT_WINDOW));
    let start_next_window = PpiTask::of(egu.tasks_trigger(EGU_NEXT_WINDOW));
    let wake_on_unknown_key = PpiTask::of(egu.tasks_trigger(EGU_UNKNOWN_KEY));

    // Window end: start the next window and restart RTC2. RTC events are synchronised from the 32 kHz
    // domain, so the group chain runs on an EGU event instead.
    channels.connect(window_end, &[start_next_window, PpiTask::of(rtc.tasks_clear())], None);

    for (g, &col) in pins.outputs.iter().enumerate() {
        let group = Some(g);

        // Pulse end: drive the output pin LOW and COUNT every watched key on it. An input edge earlier in
        // the window has already cleared a present key's counter, so COUNT leaves it at 1.
        let pulse_end_tasks: Vec<PpiTask, { MAX_SLOTS + 1 }> = once(PpiTask::of(gpiote.tasks_clr(g)))
            .chain(
                COUNTERS
                    .iter()
                    .zip(slots)
                    .filter(|(_, key)| key.pos.col as usize == col)
                    .map(|(counter, _)| counter.count_task()),
            )
            .collect();
        for tasks in pulse_end_tasks.chunks(2) {
            channels.connect(pulse_end, tasks, group);
        }

        // Next window: hand over to the next output pin. A group's channels don't fire on the event that
        // enables them (hardware assumption H1).
        if pins.outputs.len() == 1 {
            channels.connect(next_window, &[PpiTask::of(gpiote.tasks_set(g))], group);
        } else {
            let next = (g + 1) % pins.outputs.len();
            let set_next_pin = PpiTask::of(gpiote.tasks_set(next));
            let enable_next_group = PpiTask::of(ppi.tasks_chg(next).en());
            channels.connect(next_window, &[set_next_pin, enable_next_group], group);
            channels.connect(next_window, &[PpiTask::of(ppi.tasks_chg(g).dis())], group);
        }

        // Input edges: CLEAR the counter of the key that reads pressed at this output and input pin. Any
        // other edge means an unwatched key was pressed or a releasing key bounced, so wake.
        for (i, &row) in pins.inputs.iter().enumerate() {
            let edge = PpiEvent::of(gpiote.events_in(pins.input_channel(i)));
            let pos = KeyPos {
                row: row as u8,
                col: col as u8,
            };
            let key = COUNTERS.iter().zip(slots).find(|(_, key)| key.pos == pos);
            let task = match key {
                Some((counter, key)) if key.active => counter.clear_task(),
                _ => wake_on_unknown_key,
            };
            channels.connect(edge, &[task], group);
        }
    }
}

/// Enable the interrupts that wake the CPU. A key that reads pressed wakes on its first absence: a
/// bounce, the start of a release, or another key masking its input pin. A key reported pressed also
/// wakes on its confirmed release. Any unexplained input edge wakes through EGU1.
fn enable_wake_interrupts(slots: &[Slot]) {
    WOKEN.store(false, Ordering::Release);
    let egu = pac::EGU1;
    egu.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
    egu.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
    for (counter, key) in COUNTERS.iter().zip(slots) {
        counter.arm(key.active, key.pressed);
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
        timer.cc(TIMER_CC_CONFIRMED_ABSENCE).write_value(CONFIRMED_ABSENCE_COUNT);
        timer.cc(TIMER_CC_FIRST_ABSENCE).write_value(FIRST_ABSENCE_COUNT);
    }

    /// Set the count as if the key had been absent for `cycles` cycles since it was last present. 0 starts
    /// at 1, the value after a present cycle.
    fn load_absent_cycles(self, cycles: u32) {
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

    /// The key missed a cycle since it was loaded.
    fn hit_first_absence(self) -> bool {
        self.0.events_compare(TIMER_CC_FIRST_ABSENCE).read() != 0
    }

    /// The key missed `DEBOUNCE_THRESHOLD` cycles in a row: its release is confirmed.
    fn hit_confirmed_absence(self) -> bool {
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

    fn count_task(self) -> PpiTask {
        PpiTask::of(self.0.tasks_count())
    }

    fn clear_task(self) -> PpiTask {
        PpiTask::of(self.0.tasks_clear())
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
    fn set_window_count(&self, count: usize) {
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

/// Wakes the driver. Bind it to TIMER1–4 and EGU1_SWI1.
pub struct PpiInterruptHandler;

macro_rules! impl_wake_interrupt {
    ($($irq:ident => $peripheral:ident),*) => {$(
        impl Handler<typelevel::$irq> for PpiInterruptHandler {
            unsafe fn on_interrupt() {
                // The events stay set for the driver to read.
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
    fn attach_gpiote(&self, ch: usize) -> GpioteChannel {
        pac::GPIOTE.config(ch).write(|w| {
            w.set_mode(GpioteMode::Event);
            w.set_psel(self.id % 32);
            w.set_port(self.id >= 32);
            w.set_polarity(Polarity::LoToHi);
        });
        GpioteChannel(ch)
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
    fn attach_gpiote(&self, ch: usize) -> GpioteChannel {
        pac::GPIOTE.config(ch).write(|w| {
            w.set_mode(GpioteMode::Task);
            w.set_psel(self.id % 32);
            w.set_port(self.id >= 32);
            w.set_polarity(Polarity::None);
            w.set_outinit(Outinit::Low);
        });
        GpioteChannel(ch)
    }
}

/// A GPIOTE channel that controls a pin. Dropping it disables the channel, which hands the pin back to
/// GPIO.
#[must_use]
struct GpioteChannel(usize);

impl Drop for GpioteChannel {
    fn drop(&mut self) {
        pac::GPIOTE.config(self.0).write(|w| w.set_mode(GpioteMode::Disabled));
    }
}

/// Peripherals the driver drives through their registers. Owning them keeps other drivers off them.
pub struct PpiPeripherals {
    pub rtc: Peri<'static, peripherals::RTC2>,
    pub timers: (
        Peri<'static, peripherals::TIMER1>,
        Peri<'static, peripherals::TIMER2>,
        Peri<'static, peripherals::TIMER3>,
        Peri<'static, peripherals::TIMER4>,
    ),
    pub egu: Peri<'static, peripherals::EGU1>,
}
