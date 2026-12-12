//! nRF52840 [`WatchedMatrixDriver`] for col2row matrices that samples the watched keys with PPI, so the CPU
//! sleeps while keys are held.
//!
//! Terms used throughout:
//! - **Output pin**: a column, driven HIGH to scan it. **Input pin**: a row, with a pull-down.
//! - **Slot**: the index of a watched key. Slot `i` counts in counter `i`.
//! - **Cycle**: `matrix_scan_interval_us`, one sample per watched key. RTC2 splits it into one **window** per
//!   watched output pin: the first takes most of the cycle, the others 3 ticks each. Each window ends with a
//!   one-tick **pulse** on its output pin, so all pulses fall at the end of the cycle.
//! - A key is **present** in a cycle if its input pin rises during its output pin's pulse.
//!
//! The PPI routes each present key's input edge to CLEAR on its TIMER, and each pulse end to COUNT.
//! So a TIMER counts the cycles since the key was last present, and its compares wake the CPU on the
//! first absence and on a confirmed release. See `docs/docs/main/docs/development/ppi_matrix.md` for the full design.
//!
//! The PPI channels limit which keys fit: up to 4 keys on 1–2 output pins, except 2 + 2 keys on 4 input pins,
//! and 3 keys on 3 output pins if they use at most 2 input pins. The cycle limits the output pins: each one after
//! the first needs 3 more ticks than the 4 the first needs. Keys that don't fit are polled.
//!
//! The driver owns RTC2, TIMER1–4, EGU1, GPIOTE channels 0–7, PPI channels 0–16 and PPI groups 0–3 through
//! [`PpiPeripherals`], as tuples of zero-sized peripherals. It reads each one's number from its type, which compiles
//! to a constant, so it only writes registers it owns and stores nothing to find them. It lends them with
//! [`Peri::reborrow`], which is zero-sized too, unlike a reference. The types also keep the hardware's rules:
//! - The CPU writes RTC2 only while it is stopped ([`WindowClock`], nRF52840 anomaly 179).
//! - A TIMER is read only while started, and every started TIMER is shut down ([`Counting`], nRF52 anomaly 78).
//! - A PPI channel is linked only while disabled: linking borrows the [`PpiResources`], and [`Sampling`] holds
//!   them while the channels run.

use core::future::{pending, poll_fn};
use core::marker::PhantomData;
use core::task::Poll;

use embassy_futures::select::{select_array, select3};
use embassy_nrf::gpio::{Input, InterruptHandler as GpioInterruptHandler, Level, Output, OutputDrive, Pin, Pull};
use embassy_nrf::gpiote::GpiotePin;
use embassy_nrf::interrupt::typelevel::{self, Binding, Handler};
use embassy_nrf::interrupt::{Interrupt, InterruptExt, Priority};
use embassy_nrf::mode::Async;
use embassy_nrf::pac::common::{RW, Reg, W};
use embassy_nrf::pac::gpiote::vals::{Mode as GpioteMode, Outinit, Polarity};
use embassy_nrf::{Peri, PeripheralType, gpiote, pac, peripherals, ppi};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};
use futures::future::Either;
use heapless::Vec;
use rmk_types::key_position::KeyPos;

use super::{DEBOUNCE_MS, KeyStates, WatchedKey, WatchedMatrixDriver, WatcherFull};
use crate::MATRIX_SCAN_INTERVAL_US;

/// One counter per watched key, so as many slots as there are counter TIMERs.
const MAX_SLOTS: usize = <CounterTimers<'static> as Peripherals>::LEN;
/// The output pins whose windows fit in a cycle, one per slot at most.
const MAX_WINDOWS: usize = {
    let fit = (WindowClock::CYCLE_TICKS - WindowClock::MIN_LONG_WINDOW_TICKS) / WindowClock::SHORT_WINDOW_TICKS + 1;
    if fit < MAX_SLOTS as u32 {
        fit as usize
    } else {
        MAX_SLOTS
    }
};
/// MPSL owns interrupt priorities 0 and 1.
const PRIORITY: Priority = Priority::P3;

/// A key the PPI loop watches, with a copy of its debounce state. Slot `i` counts in counter `i`.
#[derive(Clone, Copy)]
struct Slot {
    pos: KeyPos,
    key: WatchedKey,
}

pub struct PpiMatrixDriver<const ROW: usize, const COL: usize> {
    pins: MatrixPins<ROW, COL>,
    ppi: PpiResources<'static>,
    timers: CounterTimers<'static>,
    clock: WindowClock,
}

struct MatrixPins<const ROW: usize, const COL: usize> {
    rows: [PpiInputPin; ROW],
    cols: [PpiOutputPin; COL],
}

impl<const ROW: usize, const COL: usize> MatrixPins<ROW, COL> {
    /// Sleep until an input pin that isn't in `watched` goes HIGH. The watched input pins pulse every cycle, so
    /// they would end the wait at once. `each_mut` hands out the pins in row order.
    async fn wait_for_unwatched_high(&mut self, watched: &[u8]) {
        let mut row = 0;
        select_array(self.rows.each_mut().map(|row_pin| {
            let is_watched = lists(watched, row);
            row += 1;
            if is_watched {
                Either::Left(pending())
            } else {
                Either::Right(row_pin.pin.wait_for_high())
            }
        }))
        .await;
    }
}

/// The peripherals the PPI loop runs on. Window `g` uses the `g`th pulse channel and PPI group, and input pin `i`
/// the `i`th sense channel.
struct PpiResources<'d> {
    pulse_channels: PulseChannels<'d>,
    groups: WindowGroups<'d>,
    sense_channels: SenseChannels<'d>,
    channels: FreePpiChannels<'d>,
    /// Held only to own it; the driver reaches its registers through `pac`.
    _egu: Peri<'d, peripherals::EGU1>,
}

impl PpiResources<'_> {
    fn reborrow(&mut self) -> PpiResources<'_> {
        PpiResources {
            pulse_channels: self.pulse_channels.reborrow(),
            groups: self.groups.reborrow(),
            sense_channels: self.sense_channels.reborrow(),
            channels: self.channels.reborrow(),
            _egu: self._egu.reborrow(),
        }
    }

    #[inline(always)]
    fn window(&self, g: usize) -> Window {
        Window {
            pulse: GpioteChannel(self.pulse_channels.first() + g),
            group: PpiGroup(self.groups.first() + g),
        }
    }

    #[inline(always)]
    fn sense(&self, i: usize) -> GpioteChannel {
        GpioteChannel(self.sense_channels.first() + i)
    }
}

impl<const ROW: usize, const COL: usize> PpiMatrixDriver<ROW, COL> {
    pub fn new(
        row_pins: [PpiInputPin; ROW],
        col_pins: [PpiOutputPin; COL],
        peripherals: PpiPeripherals,
        _irq: impl PpiInterrupts,
    ) -> Self {
        const {
            // Each slot adds at most one output and one input pin.
            core::assert!(
                <PulseChannels<'static> as Peripherals>::LEN == MAX_SLOTS
                    && <WindowGroups<'static> as Peripherals>::LEN == MAX_SLOTS
                    && <SenseChannels<'static> as Peripherals>::LEN == MAX_SLOTS,
                "the PPI matrix needs a window and a sense channel per slot"
            );
            core::assert!(
                WindowClock::INTERVAL_TICKS >= WindowClock::MIN_LONG_WINDOW_TICKS,
                "the PPI matrix needs a matrix_scan_interval_us of at least 123 (4 RTC ticks)"
            );
            core::assert!(
                Counter::CONFIRMED_ABSENCE_COUNT > Counter::FIRST_ABSENCE_COUNT,
                "the PPI matrix needs a debounce time of at least 2 scan intervals"
            );
        }
        for &Counter(timer) in &COUNTERS {
            timer
                .mode()
                .write(|w| w.set_mode(pac::timer::vals::Mode::LowPowerCounter));
            timer
                .bitmode()
                .write(|w| w.set_bitmode(pac::timer::vals::Bitmode::_32bit));
            timer
                .cc(Counter::CC_CONFIRMED_ABSENCE)
                .write_value(Counter::CONFIRMED_ABSENCE_COUNT);
            timer
                .cc(Counter::CC_FIRST_ABSENCE)
                .write_value(Counter::FIRST_ABSENCE_COUNT);
        }
        for &irq in &INTERRUPTS {
            irq.set_priority(PRIORITY);
            irq.unpend();
            unsafe { irq.enable() };
        }
        let PpiPeripherals {
            rtc,
            egu,
            timers,
            pulse_channels,
            ppi_groups,
            sense_channels,
            ppi_channels,
        } = peripherals;
        Self {
            pins: MatrixPins {
                rows: row_pins,
                cols: col_pins,
            },
            ppi: PpiResources {
                pulse_channels,
                groups: ppi_groups,
                sense_channels,
                channels: ppi_channels,
                _egu: egu,
            },
            timers,
            clock: WindowClock::new(rtc),
        }
    }
}

impl<const ROW: usize, const COL: usize> WatchedMatrixDriver<ROW, COL> for PpiMatrixDriver<ROW, COL> {
    fn scan(&mut self) -> [[bool; ROW]; COL] {
        // A watch leaves the output pins of unwatched keys HIGH.
        for col_pin in &mut self.pins.cols {
            col_pin.pin.set_low();
        }
        let mut active = [[false; ROW]; COL];
        for (col_pin, active) in self.pins.cols.iter_mut().zip(&mut active) {
            // Let the input pins discharge through the pull-downs (< 1 µs) from the previous output pin.
            cortex_m::asm::delay(64);
            // Reading a GPIO takes longer than an input pin needs to rise.
            col_pin.pin.set_high();
            for (row_pin, active) in self.pins.rows.iter().zip(active) {
                *active = row_pin.pin.is_high();
            }
            col_pin.pin.set_low();
        }
        active
    }

    async fn watch(&mut self, keys: &mut KeyStates<ROW, COL>) -> Result<(), WatcherFull> {
        let mut watched = Watched::default();
        for (pos, key) in keys.needing_watch() {
            // There is one counter per slot.
            watched.slots.push(Slot { pos, key }).map_err(|_| WatcherFull)?;
            if !lists(&watched.outputs, pos.col) {
                if watched.outputs.len() == MAX_WINDOWS {
                    return Err(WatcherFull);
                }
                watched.outputs.push(pos.col).ok();
            }
            if !lists(&watched.inputs, pos.row) {
                watched.inputs.push(pos.row).ok();
            }
        }
        // Output pins of unwatched keys go HIGH, so a press on one raises its input pin.
        for (col, col_pin) in self.pins.cols.iter_mut().enumerate() {
            if !lists(&watched.outputs, col as u8) {
                col_pin.pin.set_high();
            }
        }
        if watched.slots.is_empty() {
            self.pins.wait_for_unwatched_high(&[]).await;
            return Ok(());
        }
        self.ppi.link(&watched)?;

        let clock = self.clock.stopped();
        let counting = Counting::start(self.timers.reborrow(), &watched.slots);
        let sampling = Sampling::start(&mut self.pins, self.ppi.reborrow(), &watched, clock);
        let slept_at = Instant::now();
        // The hardware sees bounces but can't time a steady press, so wake when the earliest press debounce ends.
        let press_debounce_end = (watched.slots.iter())
            .filter_map(|slot| match slot.key {
                WatchedKey::Pressing(left) => Some(left),
                WatchedKey::Held | WatchedKey::Releasing(_) => None,
            })
            .min()
            .map(|left| slept_at + Duration::from_millis(left.into()));
        let woke_at = sampling.sleep(&counting, press_debounce_end).await;

        // Read the counters back. The PPI loop gave the pins back to GPIO: the watched output pins are LOW
        // again, the unwatched ones still HIGH, so an input pin that reads high is held by an unwatched key,
        // which hides the edges of the watched keys on it.
        // Only the sleep counts, not the setup before it, so a press debounce never ends early.
        let slept = (woke_at - slept_at).as_millis().min(DEBOUNCE_MS.into()) as u8;
        for (counter, slot) in counting.slots(&watched.slots) {
            let masked = self.pins.rows[slot.pos.row as usize].pin.is_high();
            let time_left = match slot.key {
                WatchedKey::Held | WatchedKey::Releasing(_) => {
                    // Whole milliseconds, rounded down, so a release debounce never ends early. The CPU wakes on
                    // a confirmed release, so the count stays small.
                    let absent = counter.absent_cycles();
                    let absent_ms = (absent as u64 * WindowClock::CYCLE_TICKS as u64 * 1000 / 32_768) as u32;
                    (absent > 0).then(|| (DEBOUNCE_MS as u32).saturating_sub(absent_ms) as u8)
                }
                // A missed edge is a bounce, which restarts the press debounce, unless the input pin is
                // masked.
                WatchedKey::Pressing(_) if counter.hit_first_absence() && !masked => Some(DEBOUNCE_MS),
                WatchedKey::Pressing(left) => Some(left.saturating_sub(slept)),
            };
            keys.set_time_left(slot.pos, time_left);
        }
        Ok(())
    }
}

/// The PPI loop sampling the watched keys while the CPU sleeps. It holds the pins, so nothing else drives them
/// while GPIOTE controls them, the PPI resources, so nothing links a running channel, and RTC2 while it runs.
/// Dropping it stops the loop and RTC2 and gives the pins back to GPIO.
#[must_use]
struct Sampling<'s, const ROW: usize, const COL: usize> {
    pins: &'s mut MatrixPins<ROW, COL>,
    ppi: PpiResources<'s>,
    watched: &'s Watched,
    _clock: RunningClock<'s>,
}

impl<'s, const ROW: usize, const COL: usize> Sampling<'s, ROW, COL> {
    /// Hand the pins to GPIOTE and start the loop [`PpiResources::link`] linked.
    fn start(
        pins: &'s mut MatrixPins<ROW, COL>,
        ppi: PpiResources<'s>,
        watched: &'s Watched,
        clock: StoppedClock<'s>,
    ) -> Self {
        for (g, &col) in watched.outputs.iter().enumerate() {
            ppi.window(g).pulse.pulse(&pins.cols[col as usize]);
        }
        for (i, &row) in watched.inputs.iter().enumerate() {
            ppi.sense(i).sense(&pins.rows[row as usize]);
        }
        // Wake on any input edge that no watched key explains.
        let egu = pac::EGU1;
        egu.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
        egu.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));

        // Start the first window by hand: the PPI loop starts every later window from the one before. Its pulse
        // comes at the end of the cycle, so the first sample of every key is about a cycle after the CPU's scan.
        let clock = clock.start(watched.outputs.len());
        ppi.window(0).group.task_enable().write_value(1);
        Self {
            pins,
            ppi,
            watched,
            _clock: clock,
        }
    }

    /// Sleep until a watched key may have changed, another key is pressed or `deadline` passes, and return when
    /// it woke.
    async fn sleep(self, counting: &Counting<'_>, deadline: Option<Instant>) -> Instant {
        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            // The interrupts only wake the task; their events stay set.
            if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 || counting.woke(&self.watched.slots) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // A press of an unwatched key raises its input pin, as its output pin is HIGH.
        let unwatched_press = self.pins.wait_for_unwatched_high(&self.watched.inputs);
        let deadline = match deadline {
            Some(at) => Either::Left(Timer::at(at)),
            None => Either::Right(pending()),
        };
        select3(interrupt, unwatched_press, deadline).await;
        Instant::now()
    }
}

impl<const ROW: usize, const COL: usize> Drop for Sampling<'_, ROW, COL> {
    fn drop(&mut self) {
        // Disabling the links stops the loop at once. The counters keep their values.
        pac::PPI.chenclr().write(|w| w.0 = self.ppi.channels.mask());
        // Clear RTC2 with the stop, so the next watch writes its compares at a count of 0.
        pac::RTC2.tasks_stop().write_value(1);
        pac::RTC2.tasks_clear().write_value(1);
        pac::EGU1.intenclr().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
        // Released GPIOTE channels give their pins back to GPIO, which drives the watched output pins LOW.
        let owned = self.ppi.pulse_channels.mask() | self.ppi.sense_channels.mask();
        for ch in (0..32).filter(|ch| owned >> ch & 1 != 0) {
            GpioteChannel(ch).release();
        }
    }
}

/// The keys of a watch, one slot each, and the indices of the output and input pins they use, in first-seen order.
/// Output pin `outputs[g]` gets window `g`; input pin `inputs[i]` gets sense channel `i`.
#[derive(Default)]
struct Watched {
    slots: Vec<Slot, MAX_SLOTS, u8>,
    outputs: Vec<u8, MAX_SLOTS, u8>,
    inputs: Vec<u8, MAX_SLOTS, u8>,
}

/// Whether `pins` lists `pin`.
#[expect(
    clippy::manual_contains,
    reason = "`<[u8]>::contains` compiles to a memchr routine several times the size of this loop"
)]
fn lists(pins: &[u8], pin: u8) -> bool {
    pins.iter().any(|&listed| listed == pin)
}

/// EGU1 event that hands the PPI loop to the next output pin.
const EGU_NEXT_WINDOW: usize = 0;
/// EGU1 event for an input edge in a window where no watched key explains it.
const EGU_UNKNOWN_KEY: usize = 1;

impl PpiResources<'_> {
    /// Link the PPI loop for the watched keys. Fails if the links need more PPI channels than the driver owns.
    fn link(&mut self, watched: &Watched) -> Result<(), WatcherFull> {
        let (rtc, egu) = (pac::RTC2, pac::EGU1);
        // A channel connects two registers by their fixed addresses: `event` triggers `task`, and `fork` through
        // the channel's fork.
        fn connect(ch: usize, event: Reg<u32, RW>, task: Reg<u32, W>, fork: Option<Reg<u32, W>>) {
            let ppi = pac::PPI;
            ppi.ch(ch).eep().write_value(event.as_ptr() as u32);
            ppi.ch(ch).tep().write_value(task.as_ptr() as u32);
            ppi.fork(ch)
                .tep()
                .write_value(fork.map_or(0, |fork| fork.as_ptr() as u32));
        }

        let windows = watched.outputs.len();
        let mut free = self.channels.mask();
        // Window end: start the next window and restart RTC2. RTC events are synchronised from the 32 kHz
        // domain, so the group chain runs on an EGU event instead. The short windows share one link, in each of
        // their groups: when a group enables the next one and disables itself at once, the enable wins for a
        // link in both (nRF52840 PS, PPI).
        let short_end = free.trailing_zeros() as usize;
        if windows > 1 {
            free &= free - 1;
            connect(
                short_end,
                rtc.events_compare(WindowClock::CC_SHORT_END),
                egu.tasks_trigger(EGU_NEXT_WINDOW),
                Some(rtc.tasks_clear()),
            );
        }

        for (g, &col) in watched.outputs.iter().enumerate() {
            let window = self.window(g);
            // Connect the next free channel in this window. It joins the window's PPI group, which is enabled only
            // during the window.
            let mut links = if g == 0 { 0 } else { 1 << short_end };
            let mut link = |event: Reg<u32, RW>, task: Reg<u32, W>, fork: Option<Reg<u32, W>>| {
                if free == 0 {
                    return Err(WatcherFull);
                }
                let ch = free.trailing_zeros() as usize;
                free &= free - 1;
                connect(ch, event, task, fork);
                links |= 1 << ch;
                Ok(())
            };
            let next_window = egu.events_triggered(EGU_NEXT_WINDOW);

            // Pulse start, one tick before the window ends. The first window takes the rest of the cycle, so all
            // pulses fall at the end of it, and it ends on compares of its own.
            let pulse_start = if g == 0 {
                link(
                    rtc.events_compare(WindowClock::CC_LONG_END),
                    egu.tasks_trigger(EGU_NEXT_WINDOW),
                    Some(rtc.tasks_clear()),
                )?;
                WindowClock::CC_LONG_PULSE
            } else {
                WindowClock::CC_SHORT_PULSE
            };
            link(rtc.events_compare(pulse_start), window.pulse.task_set(), None)?;

            // Pulse end, with the window: drive the output pin LOW and COUNT every watched key on it, two tasks
            // per link. An input edge during the pulse has already cleared a present key's counter, so COUNT
            // leaves it at 1.
            let mut unlinked = Some(window.pulse.task_clr());
            for (counter, slot) in COUNTERS.iter().zip(&watched.slots) {
                if slot.pos.col == col {
                    let count = counter.0.tasks_count();
                    match unlinked.take() {
                        Some(task) => link(next_window, task, Some(count))?,
                        None => unlinked = Some(count),
                    }
                }
            }
            if let Some(task) = unlinked {
                link(next_window, task, None)?;
            }

            // Next window: hand over to the next output pin. A group's channels don't fire on the event that
            // enables them (hardware assumption H1).
            if windows > 1 {
                let next = self.window((g + 1) % windows);
                link(next_window, next.group.task_enable(), Some(window.group.task_disable()))?;
            }

            // Input edges: CLEAR the counter of the key that reads pressed at this output and input pin. Any
            // other edge means an unwatched key was pressed or a releasing key bounced, so wake.
            for (i, &row) in watched.inputs.iter().enumerate() {
                let slot = (COUNTERS.iter().zip(&watched.slots)).find(|(_, slot)| slot.pos == KeyPos { row, col });
                let task = match slot {
                    Some((counter, slot)) if slot.key.active() => counter.0.tasks_clear(),
                    _ => egu.tasks_trigger(EGU_UNKNOWN_KEY),
                };
                link(self.sense(i).event_in(), task, None)?;
            }
            // The groups of unused windows keep their old channels, but no link enables them.
            window.group.set(links);
        }
        Ok(())
    }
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
    /// Compare channel that fires once the key missed a debounce time of cycles, rounded up: its release is
    /// confirmed.
    const CC_CONFIRMED_ABSENCE: usize = 0;
    const CONFIRMED_ABSENCE_COUNT: u32 = (DEBOUNCE_MS as u32 * 32_768).div_ceil(WindowClock::CYCLE_TICKS * 1000) + 1;
    /// Compare channel that CAPTURE copies the count into.
    const CC_CAPTURE: usize = 2;
}

/// The counters while they count. A started TIMER draws current even in low-power counter mode while nothing counts,
/// and STOP doesn't end that (nRF52 anomaly 78), so dropping this shuts them down. SHUTDOWN keeps the mode and
/// compare values.
#[must_use]
struct Counting<'a> {
    _timers: CounterTimers<'a>,
}

impl<'a> Counting<'a> {
    /// Start counter `i` for slot `i`: a release debounce continues where it left off, a press debounce starts at
    /// "present". Wake on a key that reads pressed at its first absence: a bounce, the start of a release, or
    /// another key masking its input pin. Wake on a key reported pressed at its confirmed release.
    fn start(timers: CounterTimers<'a>, slots: &[Slot]) -> Self {
        for (Counter(timer), slot) in COUNTERS.iter().zip(slots) {
            // Whole cycles, rounded down, so a release debounce never ends early.
            let absent = match slot.key {
                WatchedKey::Releasing(left) => (DEBOUNCE_MS - left) as u32 * 32_768 / (WindowClock::CYCLE_TICKS * 1000),
                WatchedKey::Held | WatchedKey::Pressing(_) => 0,
            };
            // COUNT only works on a started timer.
            timer.tasks_start().write_value(1);
            timer.tasks_clear().write_value(1);
            for _ in 0..=absent {
                timer.tasks_count().write_value(1);
            }
            timer.events_compare(Counter::CC_CONFIRMED_ABSENCE).write_value(0);
            timer.events_compare(Counter::CC_FIRST_ABSENCE).write_value(0);
            timer.intenset().write(|w| {
                w.set_compare(Counter::CC_FIRST_ABSENCE, slot.key.active());
                w.set_compare(Counter::CC_CONFIRMED_ABSENCE, slot.key.pressed());
            });
        }
        Self { _timers: timers }
    }

    /// Each of the `slots` it started with, with its counter.
    fn slots<'s>(&self, slots: &'s [Slot]) -> impl Iterator<Item = (Started<'_>, &'s Slot)> {
        COUNTERS.iter().map(|&counter| Started(counter, PhantomData)).zip(slots)
    }

    /// A wake armed in [`Counting::start`] for the `slots` fired.
    fn woke(&self, slots: &[Slot]) -> bool {
        self.slots(slots).any(|(counter, slot)| {
            (slot.key.active() && counter.hit_first_absence())
                || (slot.key.pressed() && counter.hit_confirmed_absence())
        })
    }
}

impl Drop for Counting<'_> {
    /// Shut every counter down. SHUTDOWN does nothing to a TIMER that didn't start.
    fn drop(&mut self) {
        for &Counter(timer) in &COUNTERS {
            timer.intenclr().write(|w| {
                w.set_compare(Counter::CC_FIRST_ABSENCE, true);
                w.set_compare(Counter::CC_CONFIRMED_ABSENCE, true);
            });
            timer.tasks_shutdown().write_value(1);
        }
    }
}

/// A counter while it counts, so it can be read.
#[derive(Clone, Copy)]
struct Started<'a>(Counter, PhantomData<&'a Counting<'a>>);

impl Started<'_> {
    /// Cycles the key has been absent since it was last present.
    fn absent_cycles(self) -> u32 {
        let timer = self.0.0;
        timer.tasks_capture(Counter::CC_CAPTURE).write_value(1);
        timer.cc(Counter::CC_CAPTURE).read().saturating_sub(1)
    }

    /// The key missed a cycle since the watch started.
    fn hit_first_absence(self) -> bool {
        self.0.0.events_compare(Counter::CC_FIRST_ABSENCE).read() != 0
    }

    /// The key missed a debounce time of cycles in a row: its release is confirmed.
    fn hit_confirmed_absence(self) -> bool {
        self.0.0.events_compare(Counter::CC_CONFIRMED_ABSENCE).read() != 0
    }
}

/// RTC2, which times the windows of the PPI loop. It runs only during a watch: a CPU access to a running RTC can
/// fire a COMPARE event twice (nRF52840 anomaly 179), which would COUNT a present key as absent. So only a
/// [`StoppedClock`] writes RTC2, and [`Sampling`] only stops a [`RunningClock`].
struct WindowClock(Peri<'static, peripherals::RTC2>);

impl WindowClock {
    /// The scan interval in RTC2 ticks of 30.5 µs (32.768 kHz), rounded down.
    const INTERVAL_TICKS: u32 = (MATRIX_SCAN_INTERVAL_US as u64 * 32_768 / 1_000_000) as u32;
    /// RTC2 ticks per cycle: the scan interval. Every nRF52840 build with `async_matrix` compiles the driver, so a
    /// shorter interval is raised to the minimum here and rejected only in [`PpiMatrixDriver::new`].
    const CYCLE_TICKS: u32 = if Self::INTERVAL_TICKS < Self::MIN_LONG_WINDOW_TICKS {
        Self::MIN_LONG_WINDOW_TICKS
    } else {
        Self::INTERVAL_TICKS
    };
    /// Ticks of each window after the first. A pulse starts one tick before its window ends, and a compare of 0
    /// right after CLEAR isn't reliable, so 3 ticks is the shortest window.
    const SHORT_WINDOW_TICKS: u32 = 3;
    /// Ticks of the first window at least. The CPU writes its compares at a count of 0, and a compare written as
    /// the count or the count + 1 may not fire (nRF52840 PS, RTC), so its pulse starts at 2 at the earliest.
    const MIN_LONG_WINDOW_TICKS: u32 = 4;
    /// Compare channels of the short windows, set once: pulse start and window end.
    const CC_SHORT_PULSE: usize = 0;
    const CC_SHORT_END: usize = 1;
    /// Compare channels of the first window, which takes the rest of the cycle: pulse start and window end.
    const CC_LONG_PULSE: usize = 2;
    const CC_LONG_END: usize = 3;
    /// RTC2 tasks take effect up to ~46 µs late. Two ticks (62 µs) at 64 MHz cover it.
    const TASK_DELAY_CYCLES: u32 = 62 * 64;

    fn new(rtc: Peri<'static, peripherals::RTC2>) -> Self {
        let regs = pac::RTC2;
        regs.prescaler().write(|w| w.set_prescaler(0));
        // A PPI-triggered CLEAR lands one tick late, so a window ending at compare `n` lasts `n + 1` ticks.
        regs.cc(Self::CC_SHORT_END)
            .write(|w| w.set_compare(Self::SHORT_WINDOW_TICKS - 1));
        regs.cc(Self::CC_SHORT_PULSE)
            .write(|w| w.set_compare(Self::SHORT_WINDOW_TICKS - 2));
        // RTC events reach PPI only when routed.
        regs.evtenset().write(|w| {
            for cc in 0..4 {
                w.set_compare(cc, true);
            }
        });
        Self(rtc)
    }

    /// Wait until RTC2 has stopped and cleared: the last watch's STOP and CLEAR may not have landed yet. Spinning costs 62 µs per watch,
    /// but less code than a timer.
    fn stopped(&mut self) -> StoppedClock<'_> {
        cortex_m::asm::delay(Self::TASK_DELAY_CYCLES);
        StoppedClock(PhantomData)
    }
}

/// RTC2 while it is stopped, so the CPU may write it.
struct StoppedClock<'a>(PhantomData<&'a mut WindowClock>);

impl<'a> StoppedClock<'a> {
    /// Start cycles of `windows` windows from 0. The first window takes what the short ones leave of the cycle,
    /// so every pulse falls at the end of the cycle.
    fn start(self, windows: usize) -> RunningClock<'a> {
        let long_end = WindowClock::CYCLE_TICKS - WindowClock::SHORT_WINDOW_TICKS * (windows as u32 - 1) - 1;
        let rtc = pac::RTC2;
        rtc.cc(WindowClock::CC_LONG_END).write(|w| w.set_compare(long_end));
        rtc.cc(WindowClock::CC_LONG_PULSE)
            .write(|w| w.set_compare(long_end - 1));
        rtc.tasks_start().write_value(1);
        RunningClock(PhantomData)
    }
}

/// RTC2 while it runs, until [`Sampling`] stops it.
struct RunningClock<'a>(PhantomData<&'a mut WindowClock>);

/// One of the GPIOTE channels the driver owns, by number.
#[derive(Clone, Copy)]
struct GpioteChannel(usize);

impl GpioteChannel {
    /// Hand output pin `pin` to the channel, starting LOW, so PPI can pulse it with SET and CLR.
    fn pulse(self, pin: &PpiOutputPin) {
        pac::GPIOTE.config(self.0).write(|w| {
            w.set_mode(GpioteMode::Task);
            w.set_psel(pin.id % 32);
            w.set_port(pin.id >= 32);
            w.set_polarity(Polarity::None);
            w.set_outinit(Outinit::Low);
        });
    }

    /// Hand input pin `pin` to the channel, which raises its IN event on a rising edge.
    fn sense(self, pin: &PpiInputPin) {
        pac::GPIOTE.config(self.0).write(|w| {
            w.set_mode(GpioteMode::Event);
            w.set_psel(pin.id % 32);
            w.set_port(pin.id >= 32);
            w.set_polarity(Polarity::LoToHi);
        });
    }

    /// Give the pin back to GPIO.
    #[inline(always)]
    fn release(self) {
        pac::GPIOTE.config(self.0).write(|w| w.set_mode(GpioteMode::Disabled));
    }

    #[inline(always)]
    fn task_set(self) -> Reg<u32, W> {
        pac::GPIOTE.tasks_set(self.0)
    }

    #[inline(always)]
    fn task_clr(self) -> Reg<u32, W> {
        pac::GPIOTE.tasks_clr(self.0)
    }

    #[inline(always)]
    fn event_in(self) -> Reg<u32, RW> {
        pac::GPIOTE.events_in(self.0)
    }
}

/// One of the PPI groups the driver owns, by number.
#[derive(Clone, Copy)]
struct PpiGroup(usize);

impl PpiGroup {
    /// Make `channels` the group's channels, one bit each.
    #[inline(always)]
    fn set(self, channels: u32) {
        pac::PPI.chg(self.0).write(|w| w.0 = channels);
    }

    #[inline(always)]
    fn task_enable(self) -> Reg<u32, W> {
        pac::PPI.tasks_chg(self.0).en()
    }

    #[inline(always)]
    fn task_disable(self) -> Reg<u32, W> {
        pac::PPI.tasks_chg(self.0).dis()
    }
}

/// A window's GPIOTE channel, which pulses its output pin, and PPI group, which enables its links.
#[derive(Clone, Copy)]
struct Window {
    pulse: GpioteChannel,
    group: PpiGroup,
}

/// The kinds of numbered peripherals. Each kind is numbered from 0 on its own, and naming it keeps the blanket
/// impls of [`Numbered`] apart.
enum GpioteKind {}
enum PpiChannelKind {}
enum PpiGroupKind {}

/// A peripheral numbered among those of kind `K`. Its number is a constant of its type.
trait Numbered<K> {
    fn number(&self) -> usize;
}

impl<T: gpiote::Channel> Numbered<GpioteKind> for Peri<'_, T> {
    #[inline(always)]
    fn number(&self) -> usize {
        gpiote::Channel::number(&**self)
    }
}

/// Only configurable channels can be linked.
impl<T: ppi::ConfigurableChannel> Numbered<PpiChannelKind> for Peri<'_, T> {
    #[inline(always)]
    fn number(&self) -> usize {
        ppi::Channel::number(&**self)
    }
}

impl<T: ppi::Group> Numbered<PpiGroupKind> for Peri<'_, T> {
    #[inline(always)]
    fn number(&self) -> usize {
        ppi::Group::number(&**self)
    }
}

/// A tuple of peripherals that lends all of them at once, as [`Peri::reborrow`] lends one.
trait Peripherals {
    const LEN: usize;
    type Borrowed<'a>
    where
        Self: 'a;

    fn reborrow(&mut self) -> Self::Borrowed<'_>;
}

/// A tuple of peripherals of kind `K`. Inlined, its methods compile to constants, and the assertion in
/// [`Numbers::first`] to nothing.
trait Numbers<K>: Peripherals {
    /// One bit per peripheral.
    fn mask(&self) -> u32;

    /// The first peripheral's number. The peripherals are numbered consecutively, so the `i`th one's is
    /// `first() + i`.
    #[inline(always)]
    fn first(&self) -> usize {
        let mask = self.mask();
        let first = mask.trailing_zeros();
        core::assert!(
            mask >> first == (1 << Self::LEN) - 1,
            "the peripherals must be numbered consecutively"
        );
        first as usize
    }
}

/// Implements [`Peripherals`] and [`Numbers`] for the tuples of `Peri`s the driver uses, by the index of each one.
macro_rules! peripheral_tuple {
    ($($P:ident $i:tt),+) => {
        impl<'d, $($P: PeripheralType),+> Peripherals for ($(Peri<'d, $P>,)+) {
            const LEN: usize = [$($i),+].len();
            type Borrowed<'a>
                = ($(Peri<'a, $P>,)+)
            where
                Self: 'a;

            fn reborrow(&mut self) -> Self::Borrowed<'_> {
                ($(self.$i.reborrow(),)+)
            }
        }

        impl<'d, Kind, $($P: PeripheralType),+> Numbers<Kind> for ($(Peri<'d, $P>,)+)
        where
            $(Peri<'d, $P>: Numbered<Kind>),+
        {
            #[inline(always)]
            fn mask(&self) -> u32 {
                0 $(| 1 << Numbered::<Kind>::number(&self.$i))+
            }
        }
    };
}

peripheral_tuple!(P0 0, P1 1, P2 2, P3 3);
peripheral_tuple!(
    P0 0, P1 1, P2 2, P3 3, P4 4, P5 5, P6 6, P7 7, P8 8, P9 9, P10 10, P11 11, P12 12, P13 13, P14 14, P15 15, P16 16
);

static WAKER: AtomicWaker = AtomicWaker::new();

/// Wakes the driver. Bind it to TIMER1–4 and EGU1_SWI1.
pub struct PpiInterruptHandler;

/// Declares the TIMERs that count the watched keys, and the interrupts that wake the driver: theirs and EGU1's.
macro_rules! counter_timers {
    ($($timer:ident),*) => {
        /// The TIMERs that count the watched keys, one per slot.
        type CounterTimers<'d> = ($(Peri<'d, peripherals::$timer>,)*);

        /// Slot `i` counts in `COUNTERS[i]`, the `i`th of [`CounterTimers`].
        const COUNTERS: [Counter; MAX_SLOTS] = [$(Counter(pac::$timer)),*];

        const INTERRUPTS: [Interrupt; MAX_SLOTS + 1] = [$(Interrupt::$timer,)* Interrupt::EGU1_SWI1];

        /// Binds every interrupt the driver uses to [`PpiInterruptHandler`].
        pub trait PpiInterrupts:
            $(Binding<typelevel::$timer, PpiInterruptHandler> +)* Binding<typelevel::EGU1_SWI1, PpiInterruptHandler>
        {
        }

        impl<I> PpiInterrupts for I where
            I: $(Binding<typelevel::$timer, PpiInterruptHandler> +)* Binding<typelevel::EGU1_SWI1, PpiInterruptHandler>
        {
        }

        $(
            impl Handler<typelevel::$timer> for PpiInterruptHandler {
                unsafe fn on_interrupt() {
                    wake();
                }
            }
        )*

        impl Handler<typelevel::EGU1_SWI1> for PpiInterruptHandler {
            unsafe fn on_interrupt() {
                wake();
            }
        }
    };
}

/// Disable every interrupt the driver uses and wake it. Any of them ends the sleep, and the events stay set for the
/// driver to read. Not inlined, so the interrupts share one copy.
#[inline(never)]
fn wake() {
    for &Counter(timer) in &COUNTERS {
        timer.intenclr().write(|w| w.0 = u32::MAX);
    }
    pac::EGU1.intenclr().write(|w| w.0 = u32::MAX);
    // Flush the writes so the interrupt doesn't pend again on return.
    pac::EGU1.intenclr().read();
    WAKER.wake();
}

counter_timers!(TIMER1, TIMER2, TIMER3, TIMER4);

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
    /// For the bootmagic check at boot, before the matrix takes the pin.
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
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
    /// For the bootmagic check at boot, before the matrix takes the pin.
    pub fn set_high(&mut self) {
        self.pin.set_high();
    }

    /// For the bootmagic check at boot, before the matrix takes the pin.
    pub fn set_low(&mut self) {
        self.pin.set_low();
    }
}

/// One GPIOTE channel per window, which pulses its output pin.
type PulseChannels<'d> = (
    Peri<'d, peripherals::GPIOTE_CH0>,
    Peri<'d, peripherals::GPIOTE_CH1>,
    Peri<'d, peripherals::GPIOTE_CH2>,
    Peri<'d, peripherals::GPIOTE_CH3>,
);

/// One PPI group per window, which enables the window's links.
type WindowGroups<'d> = (
    Peri<'d, peripherals::PPI_GROUP0>,
    Peri<'d, peripherals::PPI_GROUP1>,
    Peri<'d, peripherals::PPI_GROUP2>,
    Peri<'d, peripherals::PPI_GROUP3>,
);

/// One GPIOTE channel per watched input pin.
type SenseChannels<'d> = (
    Peri<'d, peripherals::GPIOTE_CH4>,
    Peri<'d, peripherals::GPIOTE_CH5>,
    Peri<'d, peripherals::GPIOTE_CH6>,
    Peri<'d, peripherals::GPIOTE_CH7>,
);

/// Channels 0–16, the ones MPSL and the SoftDevice Controller leave free.
type FreePpiChannels<'d> = (
    Peri<'d, peripherals::PPI_CH0>,
    Peri<'d, peripherals::PPI_CH1>,
    Peri<'d, peripherals::PPI_CH2>,
    Peri<'d, peripherals::PPI_CH3>,
    Peri<'d, peripherals::PPI_CH4>,
    Peri<'d, peripherals::PPI_CH5>,
    Peri<'d, peripherals::PPI_CH6>,
    Peri<'d, peripherals::PPI_CH7>,
    Peri<'d, peripherals::PPI_CH8>,
    Peri<'d, peripherals::PPI_CH9>,
    Peri<'d, peripherals::PPI_CH10>,
    Peri<'d, peripherals::PPI_CH11>,
    Peri<'d, peripherals::PPI_CH12>,
    Peri<'d, peripherals::PPI_CH13>,
    Peri<'d, peripherals::PPI_CH14>,
    Peri<'d, peripherals::PPI_CH15>,
    Peri<'d, peripherals::PPI_CH16>,
);

/// Peripherals the driver drives through their registers. Owning them keeps other drivers off them. List them in
/// the order of their types.
pub struct PpiPeripherals {
    pub rtc: Peri<'static, peripherals::RTC2>,
    pub egu: Peri<'static, peripherals::EGU1>,
    pub timers: CounterTimers<'static>,
    pub pulse_channels: PulseChannels<'static>,
    pub ppi_groups: WindowGroups<'static>,
    pub sense_channels: SenseChannels<'static>,
    pub ppi_channels: FreePpiChannels<'static>,
}
