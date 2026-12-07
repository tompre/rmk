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
//! The driver owns RTC2, TIMER1–4, EGU1, GPIOTE channels 0–7, PPI channels 0–16 and PPI groups 0–3 through
//! [`PpiPeripherals`].

use core::future::{pending, poll_fn};
use core::iter::once;
use core::task::Poll;

use embassy_futures::select::{select_array, select3};
use embassy_nrf::gpio::{Input, InterruptHandler as GpioInterruptHandler, Level, Output, OutputDrive, Pin, Pull};
use embassy_nrf::gpiote::GpiotePin;
use embassy_nrf::interrupt::typelevel::{self, Binding, Handler};
use embassy_nrf::interrupt::{Interrupt, InterruptExt, Priority};
use embassy_nrf::mode::Async;
use embassy_nrf::pac::common::{RW, Reg, W};
use embassy_nrf::pac::gpiote::vals::{Mode as GpioteMode, Outinit, Polarity};
use embassy_nrf::{Peri, pac, peripherals};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};
use futures::future::Either;
use heapless::Vec;

use super::{DEBOUNCE_MS, KeySet, KeyWatcher, WatchedKey, WatchedMatrixDriver, WatcherFull};
use crate::event::KeyPos;

#[cfg(feature = "ppi_stats")]
mod stats;

/// One counter per watched key.
const COUNTERS: [Counter; 4] = [
    Counter(pac::TIMER1),
    Counter(pac::TIMER2),
    Counter(pac::TIMER3),
    Counter(pac::TIMER4),
];
const MAX_SLOTS: usize = COUNTERS.len();

/// A key the PPI loop watches, with a copy of its debounce state. Slot `i` uses `COUNTERS[i]`.
#[derive(Clone, Copy)]
struct Slot {
    pos: KeyPos,
    key: WatchedKey,
}

pub struct PpiMatrixDriver<const ROW: usize, const COL: usize> {
    /// Held only to own the peripherals; the driver reaches their registers through `pac`.
    _peripherals: PpiPeripherals,
    row_pins: [PpiInputPin; ROW],
    col_pins: [PpiOutputPin; COL],
    clock: WindowClock,
    #[cfg(feature = "ppi_stats")]
    stats: stats::Stats,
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
        for irq in [Interrupt::TIMER1, Interrupt::TIMER2, Interrupt::TIMER3, Interrupt::TIMER4, Interrupt::EGU1_SWI1] {
            // Set the priority before enabling: MPSL owns priorities 0 and 1.
            irq.set_priority(Priority::P3);
            irq.unpend();
            unsafe { irq.enable() };
        }
        Self {
            _peripherals: peripherals,
            row_pins,
            col_pins,
            clock: WindowClock::new(),
            #[cfg(feature = "ppi_stats")]
            stats: stats::Stats::new(),
        }
    }
}

impl<const ROW: usize, const COL: usize, const WORDS: usize> WatchedMatrixDriver<ROW, WORDS>
    for PpiMatrixDriver<ROW, COL>
{
    type KeyWatcher<'a> = PpiKeyWatcher<'a, ROW, COL>;

    fn scan(&mut self) -> KeySet<ROW, WORDS> {
        let mut active = KeySet::EMPTY;
        for (col, col_pin) in self.col_pins.iter_mut().enumerate() {
            // Let the input pins discharge through the pull-downs (< 1 µs) from the previous output pin.
            cortex_m::asm::delay(64);
            // Reading a GPIO takes longer than an input pin needs to rise.
            col_pin.pin.set_high();
            for (row, row_pin) in self.row_pins.iter().enumerate() {
                let pos = KeyPos {
                    row: row as u8,
                    col: col as u8,
                };
                active.set(pos.into(), row_pin.pin.is_high());
            }
            col_pin.pin.set_low();
        }
        active
    }

    async fn wait_for_any_key(&mut self) {
        for col_pin in &mut self.col_pins {
            col_pin.pin.set_high();
        }
        select_array(self.row_pins.each_mut().map(|row_pin| row_pin.pin.wait_for_high())).await;
        for col_pin in &mut self.col_pins {
            col_pin.pin.set_low();
        }
    }

    fn key_watcher(
        &mut self,
        keys: impl IntoIterator<Item = (KeyPos, WatchedKey)>,
    ) -> Result<PpiKeyWatcher<'_, ROW, COL>, WatcherFull> {
        let mut slots = Vec::new();
        for (pos, key) in keys {
            // There is one counter per slot.
            slots.push(Slot { pos, key }).map_err(|_| WatcherFull)?;
        }
        let pins = SlotPins::of(&slots);
        connect_links(&slots, &pins)?;
        Ok(PpiKeyWatcher {
            driver: self,
            slots,
            pins,
        })
    }
}

/// The keys to watch with the PPI loop, one slot each, with the PPI channels linked for them. Dropping it
/// ends the watch: it powers the counters down and drives the output pins LOW.
pub struct PpiKeyWatcher<'d, const ROW: usize, const COL: usize> {
    driver: &'d mut PpiMatrixDriver<ROW, COL>,
    slots: Vec<Slot, MAX_SLOTS, u8>,
    pins: SlotPins,
}

impl<const ROW: usize, const COL: usize> KeyWatcher for PpiKeyWatcher<'_, ROW, COL> {
    async fn watch(self) -> impl IntoIterator<Item = (KeyPos, Option<u8>)> {
        // Wait for the last watch's STOP before the next one writes RTC2.
        Timer::at(self.driver.clock.stopped_at + WindowClock::TASK_DELAY).await;
        // Output pins of unwatched keys stay HIGH, so a press on one raises its input pin.
        for (col, col_pin) in self.driver.col_pins.iter_mut().enumerate() {
            if !self.pins.outputs.contains(&(col as u8)) {
                col_pin.pin.set_high();
            }
        }
        let slept = Sampling::start(&mut *self.driver, &self.slots, &self.pins).sleep().await;

        // Read the counters back. The PPI loop gave the pins back to GPIO: the watched output pins are LOW
        // again, the unwatched ones still HIGH, so an input pin that reads high is held by an unwatched key,
        // which hides the edges of the watched keys on it.
        // Only the sleep counts, not the setup before it, so a press debounce never ends early.
        let slept = slept.as_millis().min(DEBOUNCE_MS.into()) as u8;
        let time_left = COUNTERS.iter().zip(&self.slots).map(|(counter, &Slot { pos, key })| {
            let masked = self.driver.row_pins[pos.row as usize].pin.is_high();
            let time_left = match key {
                WatchedKey::Held | WatchedKey::Releasing(_) => {
                    // A cycle is about 1 ms. The CPU wakes on a confirmed release, so the count stays small.
                    let absent = counter.absent_cycles();
                    (absent > 0).then(|| (DEBOUNCE_MS as u32).saturating_sub(absent) as u8)
                }
                // A missed edge is a bounce, which restarts the press debounce, unless the input pin is
                // masked.
                WatchedKey::Pressing(_) if counter.hit_first_absence() && !masked => {
                    #[cfg(feature = "ppi_stats")]
                    self.driver.stats.record_press_restart();
                    Some(DEBOUNCE_MS)
                }
                WatchedKey::Pressing(left) => Some(left.saturating_sub(slept)),
            };
            (pos, time_left)
        });
        let time_left = time_left.collect::<Vec<_, MAX_SLOTS>>();
        #[cfg(feature = "ppi_stats")]
        self.driver.stats.log_if_due();
        time_left
    }
}

impl<const ROW: usize, const COL: usize> Drop for PpiKeyWatcher<'_, ROW, COL> {
    fn drop(&mut self) {
        for counter in &COUNTERS[..self.slots.len()] {
            counter.shutdown();
        }
        for col_pin in &mut self.driver.col_pins {
            col_pin.pin.set_low();
        }
    }
}

/// The PPI loop sampling the watched keys while the CPU sleeps. It holds the driver, so nothing else drives
/// the pins while GPIOTE controls them. Dropping it stops the loop and gives the pins back to GPIO.
#[must_use]
struct Sampling<'d, const ROW: usize, const COL: usize> {
    driver: &'d mut PpiMatrixDriver<ROW, COL>,
    slots: &'d [Slot],
    pins: &'d SlotPins,
}

impl<'d, const ROW: usize, const COL: usize> Sampling<'d, ROW, COL> {
    /// Load the counters, hand the pins to GPIOTE and start the loop on the linked PPI channels.
    fn start(driver: &'d mut PpiMatrixDriver<ROW, COL>, slots: &'d [Slot], pins: &'d SlotPins) -> Self {
        for (counter, slot) in COUNTERS.iter().zip(slots) {
            // A release debounce continues where it left off; a press debounce starts at "present".
            let absent = match slot.key {
                WatchedKey::Releasing(left) => DEBOUNCE_MS - left,
                WatchedKey::Held | WatchedKey::Pressing(_) => 0,
            };
            counter.load_absent_cycles(absent);
        }
        for (g, &col) in pins.outputs.iter().enumerate() {
            driver.col_pins[col as usize].pulse_with(g);
        }
        for (i, &row) in pins.inputs.iter().enumerate() {
            driver.row_pins[row as usize].sense_edges(pins.input_channel(i));
        }

        // Wake on a key that reads pressed at its first absence: a bounce, the start of a release, or
        // another key masking its input pin. Wake on a key reported pressed at its confirmed release. Wake on
        // any input edge that no watched key explains.
        let egu = pac::EGU1;
        egu.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
        egu.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
        for (counter, Slot { key, .. }) in COUNTERS.iter().zip(slots) {
            counter.arm(key.active(), key.pressed());
        }

        // Start the first window by hand: the PPI loop starts every later window from the one before. The
        // window end link on channel 0 runs in every window.
        driver.clock.start(pins.outputs.len());
        let ppi = pac::PPI;
        ppi.chenset().write(|w| w.set_ch(0, true));
        ppi.tasks_chg(0).en().write_value(1);
        pac::GPIOTE.tasks_set(0).write_value(1);
        Self { driver, slots, pins }
    }

    /// Whether a wake armed in [`Self::start`] fired. Its interrupt only wakes the task; its event stays set.
    fn woken(slots: &[Slot]) -> bool {
        pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0
            || COUNTERS.iter().zip(slots).any(|(counter, slot)| {
                (slot.key.active() && counter.hit_first_absence())
                    || (slot.key.pressed() && counter.hit_confirmed_absence())
            })
    }

    /// Sleep until a watched key may have changed or another key is pressed, and return how long it slept.
    async fn sleep(self) -> Duration {
        let slept_at = Instant::now();
        let slots = self.slots;
        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            if Self::woken(slots) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // A press of an unwatched key raises its input pin, as its output pin is HIGH. The watched input
        // pins pulse every cycle, so their futures never complete. `each_mut` hands out the pins in row
        // order.
        let mut row = 0;
        let unwatched_press = select_array(self.driver.row_pins.each_mut().map(|row_pin| {
            let watched = self.pins.inputs.contains(&row);
            row += 1;
            if watched {
                Either::Left(pending())
            } else {
                Either::Right(row_pin.pin.wait_for_high())
            }
        }));
        // The hardware sees bounces but can't time a steady press, so wake when the earliest press
        // debounce ends.
        let press_debounce_end = (self.slots.iter())
            .filter_map(|slot| match slot.key {
                WatchedKey::Pressing(left) => Some(left),
                WatchedKey::Held | WatchedKey::Releasing(_) => None,
            })
            .min()
            .map(|left| slept_at + Duration::from_millis(left.into()));
        let deadline = match press_debounce_end {
            Some(at) => Either::Left(Timer::at(at)),
            None => Either::Right(pending()),
        };
        select3(interrupt, unwatched_press, deadline).await;
        #[cfg(feature = "ppi_stats")]
        (self.driver.stats).record_sleep(slept_at, press_debounce_end, self.slots, self.pins.outputs.len());
        slept_at.elapsed()
    }
}

impl<const ROW: usize, const COL: usize> Drop for Sampling<'_, ROW, COL> {
    fn drop(&mut self) {
        // Disabling the PPI channels stops the loop at once. The counters keep their values.
        let ppi = pac::PPI;
        ppi.chenclr().write(|w| w.0 = (1 << FREE_PPI_CHANNELS) - 1);
        self.driver.clock.stop();
        // One PPI group per window.
        for g in 0..MAX_SLOTS {
            ppi.chg(g).write(|w| w.0 = 0);
        }
        pac::EGU1.intenclr().write(|w| w.0 = u32::MAX);
        for counter in COUNTERS {
            counter.disarm();
        }
        // Disabled GPIOTE channels give their pins back to GPIO, which drives the watched output pins LOW.
        for ch in 0..self.pins.outputs.len() + self.pins.inputs.len() {
            pac::GPIOTE.config(ch).write(|w| w.set_mode(GpioteMode::Disabled));
        }
    }
}

/// The indices of the output and input pins the slots use, in first-seen order. Output pin `outputs[g]`
/// uses GPIOTE channel `g` and the PPI group of window `g`; input pin `inputs[i]` uses GPIOTE channel
/// `outputs.len() + i`.
#[derive(Default)]
struct SlotPins {
    outputs: Vec<u8, MAX_SLOTS, u8>,
    inputs: Vec<u8, MAX_SLOTS, u8>,
}

impl SlotPins {
    fn of(slots: &[Slot]) -> Self {
        let mut pins = Self::default();
        for &Slot { pos: KeyPos { row, col }, .. } in slots {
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

/// PPI channels 17–31 belong to MPSL and the SoftDevice Controller.
const FREE_PPI_CHANNELS: usize = 17;
/// EGU1 event that hands the PPI loop to the next output pin.
const EGU_NEXT_WINDOW: usize = 0;
/// EGU1 event for an input edge in a window where no watched key explains it.
const EGU_UNKNOWN_KEY: usize = 1;

/// The free PPI channels, linked one after the other while planning the loop.
struct PpiChannels {
    linked: usize,
    /// The channels of each window's PPI group. Only links that all fit join their groups.
    windows: [u32; MAX_SLOTS],
}

impl PpiChannels {
    /// Link the next free channel: `event` triggers `task`, and `fork` through the channel's fork. A link of
    /// window `g` joins the PPI group that is enabled only during that window; one without is always enabled.
    fn link(
        &mut self,
        event: Reg<u32, RW>,
        task: Reg<u32, W>,
        fork: Option<Reg<u32, W>>,
        window: Option<usize>,
    ) -> Result<(), WatcherFull> {
        let ch = self.linked;
        if ch == FREE_PPI_CHANNELS {
            return Err(WatcherFull);
        }
        // A channel connects two registers by their fixed addresses.
        let ppi = pac::PPI;
        ppi.ch(ch).eep().write_value(event.as_ptr() as u32);
        ppi.ch(ch).tep().write_value(task.as_ptr() as u32);
        ppi.fork(ch).tep().write_value(fork.map_or(0, |fork| fork.as_ptr() as u32));
        if let Some(g) = window {
            self.windows[g] |= 1 << ch;
        }
        self.linked += 1;
        Ok(())
    }
}

/// Link the PPI loop for the slots. The channels stay disabled until [`Sampling::start`]. Fails if the links
/// need more channels than are free.
fn connect_links(slots: &[Slot], pins: &SlotPins) -> Result<(), WatcherFull> {
    let (rtc, egu, gpiote, ppi) = (pac::RTC2, pac::EGU1, pac::GPIOTE, pac::PPI);
    let mut channels = PpiChannels {
        linked: 0,
        windows: [0; MAX_SLOTS],
    };

    // Window end: start the next window and restart RTC2. RTC events are synchronised from the 32 kHz
    // domain, so the group chain runs on an EGU event instead.
    let window_end = rtc.events_compare(WindowClock::CC_WINDOW_END);
    channels.link(window_end, egu.tasks_trigger(EGU_NEXT_WINDOW), Some(rtc.tasks_clear()), None)?;

    for (g, &col) in pins.outputs.iter().enumerate() {
        let window = Some(g);
        let pulse_end = rtc.events_compare(WindowClock::CC_PULSE_END);
        let next_window = egu.events_triggered(EGU_NEXT_WINDOW);

        // Pulse end: drive the output pin LOW and COUNT every watched key on it, two tasks per link. An
        // input edge earlier in the window has already cleared a present key's counter, so COUNT leaves it
        // at 1.
        let mut pulse_end_tasks = once(gpiote.tasks_clr(g)).chain(
            (COUNTERS.iter().zip(slots))
                .filter(|(_, slot)| slot.pos.col == col)
                .map(|(counter, _)| counter.0.tasks_count()),
        );
        while let Some(task) = pulse_end_tasks.next() {
            channels.link(pulse_end, task, pulse_end_tasks.next(), window)?;
        }

        // Next window: hand over to the next output pin. A group's channels don't fire on the event that
        // enables them (hardware assumption H1).
        if pins.outputs.len() == 1 {
            channels.link(next_window, gpiote.tasks_set(g), None, window)?;
        } else {
            let next = (g + 1) % pins.outputs.len();
            channels.link(next_window, gpiote.tasks_set(next), Some(ppi.tasks_chg(next).en()), window)?;
            channels.link(next_window, ppi.tasks_chg(g).dis(), None, window)?;
        }

        // Input edges: CLEAR the counter of the key that reads pressed at this output and input pin. Any
        // other edge means an unwatched key was pressed or a releasing key bounced, so wake.
        for (i, &row) in pins.inputs.iter().enumerate() {
            let slot = COUNTERS.iter().zip(slots).find(|(_, slot)| slot.pos == KeyPos { row, col });
            let task = match slot {
                Some((counter, slot)) if slot.key.active() => counter.0.tasks_clear(),
                _ => egu.tasks_trigger(EGU_UNKNOWN_KEY),
            };
            channels.link(gpiote.events_in(pins.input_channel(i)), task, None, window)?;
        }
    }

    for (g, &window) in channels.windows.iter().enumerate() {
        ppi.chg(g).write(|w| w.0 = window);
    }
    Ok(())
}

/// A watched key's TIMER in low-power counter mode. Its value is 1 after a cycle in which the key was
/// present, and `n + 1` after `n` cycles without it.
#[derive(Clone, Copy)]
struct Counter(pac::timer::Timer);

impl Counter {
    /// Compare channel that fires once the key missed a cycle.
    const CC_FIRST_ABSENCE: usize = 1;
    /// A present cycle ends at 1 (CLEAR on the input edge, then COUNT at pulse end), so one absent cycle
    /// reads 2.
    const FIRST_ABSENCE_COUNT: u32 = 2;
    /// Compare channel that fires once the key missed `DEBOUNCE_MS` cycles: its release is confirmed.
    const CC_CONFIRMED_ABSENCE: usize = 0;
    const CONFIRMED_ABSENCE_COUNT: u32 = DEBOUNCE_MS as u32 + 1;
    /// Compare channel that CAPTURE copies the count into.
    const CC_CAPTURE: usize = 2;

    fn configure(self) {
        const {
            core::assert!(
                Self::CONFIRMED_ABSENCE_COUNT > Self::FIRST_ABSENCE_COUNT,
                "the PPI matrix needs a debounce time of at least 2 ms"
            )
        };
        let timer = self.0;
        timer
            .mode()
            .write(|w| w.set_mode(pac::timer::vals::Mode::LowPowerCounter));
        timer
            .bitmode()
            .write(|w| w.set_bitmode(pac::timer::vals::Bitmode::_32bit));
        timer.cc(Self::CC_CONFIRMED_ABSENCE).write_value(Self::CONFIRMED_ABSENCE_COUNT);
        timer.cc(Self::CC_FIRST_ABSENCE).write_value(Self::FIRST_ABSENCE_COUNT);
    }

    /// Start counting as if the key had been absent for `cycles` cycles since it was last present. 0 starts
    /// at 1, the value after a present cycle.
    fn load_absent_cycles(self, cycles: u8) {
        let timer = self.0;
        // COUNT only works on a started timer.
        timer.tasks_start().write_value(1);
        timer.tasks_clear().write_value(1);
        for _ in 0..=cycles {
            timer.tasks_count().write_value(1);
        }
        timer.events_compare(Self::CC_CONFIRMED_ABSENCE).write_value(0);
        timer.events_compare(Self::CC_FIRST_ABSENCE).write_value(0);
    }

    /// Cycles the key has been absent since it was last present.
    fn absent_cycles(self) -> u32 {
        self.0.tasks_capture(Self::CC_CAPTURE).write_value(1);
        self.0.cc(Self::CC_CAPTURE).read().saturating_sub(1)
    }

    /// Power the counter down. A started TIMER draws current even in low-power counter mode while nothing
    /// counts. STOP isn't enough: a stopped TIMER keeps drawing current (nRF52 anomaly 78). SHUTDOWN keeps
    /// the mode and compare values.
    fn shutdown(self) {
        self.0.tasks_shutdown().write_value(1);
    }

    /// The key missed a cycle since it was loaded.
    fn hit_first_absence(self) -> bool {
        self.0.events_compare(Self::CC_FIRST_ABSENCE).read() != 0
    }

    /// The key missed `DEBOUNCE_MS` cycles in a row: its release is confirmed.
    fn hit_confirmed_absence(self) -> bool {
        self.0.events_compare(Self::CC_CONFIRMED_ABSENCE).read() != 0
    }

    fn arm(self, wake_on_first_absence: bool, wake_on_confirmed_absence: bool) {
        self.0.intenset().write(|w| {
            w.set_compare(Self::CC_FIRST_ABSENCE, wake_on_first_absence);
            w.set_compare(Self::CC_CONFIRMED_ABSENCE, wake_on_confirmed_absence);
        });
    }

    fn disarm(self) {
        self.0.intenclr().write(|w| w.0 = u32::MAX);
    }
}

/// RTC2, which times the windows of the PPI loop. It runs only during a watch: a CPU access to a running RTC
/// can fire a COMPARE event twice (nRF52840 anomaly 179), which would COUNT a present key as absent.
struct WindowClock {
    /// RTC2 tasks take effect up to ~46 µs late, so a STOP may not have landed yet.
    stopped_at: Instant,
}

impl WindowClock {
    /// RTC2 ticks per ~1 ms cycle at 32.768 kHz: 32 ticks of 30.5 µs.
    const CYCLE_TICKS: u32 = 32_768 / 1000;
    /// Compare channel that ends the pulse, one tick into the window.
    const CC_PULSE_END: usize = 0;
    /// Compare channel that ends the window.
    const CC_WINDOW_END: usize = 1;
    /// Two RTC ticks, which covers the ~46 µs worst case of a task.
    const TASK_DELAY: Duration = Duration::from_micros(62);

    fn new() -> Self {
        let rtc = pac::RTC2;
        rtc.prescaler().write(|w| w.set_prescaler(0));
        rtc.cc(Self::CC_PULSE_END).write(|w| w.set_compare(1));
        // RTC events reach PPI only when routed.
        rtc.evtenset().write(|w| {
            w.set_compare(Self::CC_PULSE_END, true);
            w.set_compare(Self::CC_WINDOW_END, true);
        });
        Self {
            stopped_at: Instant::MIN,
        }
    }

    /// Start cycles of `windows` windows from 0. Only call once RTC2 has settled.
    fn start(&mut self, windows: usize) {
        // A PPI-triggered RTC CLEAR lands one tick late, so a window of `CC + 1` ticks keeps the cycle at
        // about `CYCLE_TICKS` (30 ticks for 3 windows).
        let window_ticks = Self::CYCLE_TICKS / windows as u32;
        let rtc = pac::RTC2;
        rtc.cc(Self::CC_WINDOW_END).write(|w| w.set_compare(window_ticks - 1));
        rtc.tasks_clear().write_value(1);
        rtc.tasks_start().write_value(1);
    }

    fn stop(&mut self) {
        pac::RTC2.tasks_stop().write_value(1);
        self.stopped_at = Instant::now();
    }
}

static WAKER: AtomicWaker = AtomicWaker::new();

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

    /// Hand the pin to GPIOTE channel `ch`, which raises its IN event on a rising edge.
    fn sense_edges(&self, ch: usize) {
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

    /// Hand the pin to GPIOTE channel `ch`, starting LOW, so PPI can pulse it with SET and CLR.
    fn pulse_with(&self, ch: usize) {
        pac::GPIOTE.config(ch).write(|w| {
            w.set_mode(GpioteMode::Task);
            w.set_psel(self.id % 32);
            w.set_port(self.id >= 32);
            w.set_polarity(Polarity::None);
            w.set_outinit(Outinit::Low);
        });
    }
}

/// Peripherals the driver drives through their registers. Owning them keeps other drivers off them.
// Embassy has no type-erased PPI or GPIOTE channel, so each one is its own type.
#[allow(clippy::type_complexity)]
pub struct PpiPeripherals {
    pub rtc: Peri<'static, peripherals::RTC2>,
    pub timers: (
        Peri<'static, peripherals::TIMER1>,
        Peri<'static, peripherals::TIMER2>,
        Peri<'static, peripherals::TIMER3>,
        Peri<'static, peripherals::TIMER4>,
    ),
    pub egu: Peri<'static, peripherals::EGU1>,
    /// Channels 0–16, the ones MPSL and the SoftDevice Controller leave free.
    pub ppi_channels: (
        Peri<'static, peripherals::PPI_CH0>,
        Peri<'static, peripherals::PPI_CH1>,
        Peri<'static, peripherals::PPI_CH2>,
        Peri<'static, peripherals::PPI_CH3>,
        Peri<'static, peripherals::PPI_CH4>,
        Peri<'static, peripherals::PPI_CH5>,
        Peri<'static, peripherals::PPI_CH6>,
        Peri<'static, peripherals::PPI_CH7>,
        Peri<'static, peripherals::PPI_CH8>,
        Peri<'static, peripherals::PPI_CH9>,
        Peri<'static, peripherals::PPI_CH10>,
        Peri<'static, peripherals::PPI_CH11>,
        Peri<'static, peripherals::PPI_CH12>,
        Peri<'static, peripherals::PPI_CH13>,
        Peri<'static, peripherals::PPI_CH14>,
        Peri<'static, peripherals::PPI_CH15>,
        Peri<'static, peripherals::PPI_CH16>,
    ),
    /// One group per window.
    pub ppi_groups: (
        Peri<'static, peripherals::PPI_GROUP0>,
        Peri<'static, peripherals::PPI_GROUP1>,
        Peri<'static, peripherals::PPI_GROUP2>,
        Peri<'static, peripherals::PPI_GROUP3>,
    ),
    /// One channel per watched output and input pin.
    pub gpiote_channels: (
        Peri<'static, peripherals::GPIOTE_CH0>,
        Peri<'static, peripherals::GPIOTE_CH1>,
        Peri<'static, peripherals::GPIOTE_CH2>,
        Peri<'static, peripherals::GPIOTE_CH3>,
        Peri<'static, peripherals::GPIOTE_CH4>,
        Peri<'static, peripherals::GPIOTE_CH5>,
        Peri<'static, peripherals::GPIOTE_CH6>,
        Peri<'static, peripherals::GPIOTE_CH7>,
    ),
}
