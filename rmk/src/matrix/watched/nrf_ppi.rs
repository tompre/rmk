//! nRF52840 [`WatchedMatrixDriver`] for col2row matrices that samples the watched keys with PPI, so the CPU
//! sleeps while keys are held.
//!
//! Terms used throughout:
//! - **Output pin**: a column, driven HIGH to scan it. **Input pin**: a row, with a pull-down.
//! - **Slot**: the index of a watched key. Slot `i` counts in counter `i`.
//! - **Cycle**: `matrix_scan_interval_us`, one sample per watched key. RTC2 splits it into one **window** per
//!   watched output pin: the first takes most of the cycle, the others 3 ticks each. Each window ends with a
//!   **pulse** on its output pin, so all pulses fall at the end of the cycle.
//! - A key is **present** in a cycle if its input pin rises during its output pin's pulse.
//!
//! A single watched key clocks RTC2 itself. A compare starts its pulse, and its input edge ends the pulse and
//! restarts RTC2. While the key is absent the pulse stays on and RTC2 runs on, so RTC2 counts the time since the
//! key was last present, and its compares wake the CPU on the first absence and on a confirmed release.
//!
//! More keys need a TIMER each. The PPI routes each key's input edge to CLEAR on its TIMER, and each pulse end to
//! COUNT, so a TIMER counts the cycles since the key was last present, and its compares wake the CPU in the same
//! two cases. See `docs/docs/main/docs/development/ppi_matrix.md` for the full design.
//!
//! The driver uses only the peripherals in its [`PpiPeripherals`]: RTC2, and any PPI channels, PPI groups, GPIOTE
//! channels, TIMER1–4 and EGU1–5. Keys that don't fit them are polled:
//! - one key needs 2 GPIOTE channels and 2 PPI channels;
//! - more keys need a TIMER each;
//! - keys on more than one output pin need a PPI group per output pin and an EGU.
//!
//! It reads each peripheral's number from its type, so the numbers are constants, and it only writes registers
//! it owns. The types also keep the hardware's rules:
//! - The CPU writes RTC2 only while it is stopped ([`WindowClock`], nRF52840 anomaly 179).
//! - A TIMER is read only while started, and every started TIMER is shut down ([`Counting`], nRF52 anomaly 78).
//! - A PPI channel is linked only while disabled: linking borrows the [`Wiring`], and [`Sampling`] holds it
//!   while the channels run.

use core::future::{pending, poll_fn};
use core::marker::PhantomData;
use core::task::Poll;

use embassy_futures::select::{Either3, select_array, select3};
use embassy_nrf::gpio::{Input, InterruptHandler as GpioInterruptHandler, Level, Output, OutputDrive, Pin, Pull};
use embassy_nrf::gpiote::GpiotePin;
use embassy_nrf::interrupt::typelevel::{self, Binding, Handler};
use embassy_nrf::interrupt::{Interrupt, InterruptExt, Priority};
use embassy_nrf::mode::Async;
use embassy_nrf::pac::common::{RW, Reg, W};
use embassy_nrf::pac::gpiote::vals::{Mode as GpioteMode, Outinit, Polarity};
use embassy_nrf::{Peri, PeripheralType, pac, peripherals};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};
use futures::future::Either;
use heapless::Vec;
use rmk_types::key_position::KeyPos;

use super::{DEBOUNCE_MS, KeyStates, WatchedKey, WatchedMatrixDriver, WatcherFull, count, stat};
use crate::MATRIX_SCAN_INTERVAL_US;

/// The most keys the driver watches together: one per counter TIMER, TIMER1–4.
const MAX_SLOTS: usize = 4;
/// MPSL owns interrupt priorities 0 and 1.
const PRIORITY: Priority = Priority::P3;

/// A key the PPI loop watches, with a copy of its debounce state. Slot `i` counts in counter `i`.
#[derive(Clone, Copy)]
struct Slot {
    pos: KeyPos,
    key: WatchedKey,
}

pub struct PpiMatrixDriver<const ROW: usize, const COL: usize, R> {
    pins: MatrixPins<ROW, COL>,
    /// Held only to own them; the driver reaches their registers through `pac`, by the numbers in their types.
    _peripherals: R,
    wiring: Wiring,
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

impl<const ROW: usize, const COL: usize, R: PpiResources> PpiMatrixDriver<ROW, COL, R> {
    pub fn new<I>(row_pins: [PpiInputPin; ROW], col_pins: [PpiOutputPin; COL], peripherals: R, _irq: I) -> Self
    where
        R: PpiInterrupts<I>,
    {
        const {
            core::assert!(
                R::GPIOTE_CHANNELS.count_ones() >= 2 && R::PPI_CHANNELS.count_ones() >= 2,
                "the PPI matrix needs at least 2 GPIOTE channels and 2 PPI channels to watch a key"
            );
            core::assert!(
                R::COUNTERS.len() <= MAX_SLOTS,
                "the PPI matrix takes at most 4 counter TIMERs"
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
        for counter in R::COUNTERS {
            let timer = counter.timer;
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
        let irqs = (R::COUNTERS.iter().map(|counter| counter.irq))
            .chain(R::EGU.map(|egu| egu.irq))
            .chain([Interrupt::RTC2]);
        for irq in irqs {
            irq.set_priority(PRIORITY);
            irq.unpend();
            unsafe { irq.enable() };
        }
        Self {
            pins: MatrixPins {
                rows: row_pins,
                cols: col_pins,
            },
            _peripherals: peripherals,
            wiring: Wiring,
            clock: WindowClock::new(),
        }
    }
}

impl<const ROW: usize, const COL: usize, R: PpiResources> WatchedMatrixDriver<ROW, COL>
    for PpiMatrixDriver<ROW, COL, R>
{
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
            watched.slots.push(Slot { pos, key }).map_err(|_| {
                count(stat::FULL_KEYS, 1);
                WatcherFull
            })?;
            // Each slot adds at most one output and one input pin.
            if !lists(&watched.outputs, pos.col) {
                watched.outputs.push(pos.col).ok();
            }
            if !lists(&watched.inputs, pos.row) {
                watched.inputs.push(pos.row).ok();
            }
        }
        // One key clocks RTC2 itself. More keys need a counter each, and more output pins a PPI group each and EGU
        // to chain their windows. Each pin takes a GPIOTE channel.
        let (slots, windows) = (watched.slots.len(), watched.outputs.len());
        let full = if slots > 1 && slots > R::COUNTERS.len() {
            Some(stat::FULL_TIMERS)
        } else if windows > 1
            && (R::EGU.is_none()
                || windows > R::PPI_GROUPS.count_ones() as usize
                || windows > WindowClock::MAX_WINDOWS)
        {
            Some(stat::FULL_COLUMNS)
        } else if windows + watched.inputs.len() > R::GPIOTE_CHANNELS.count_ones() as usize {
            Some(stat::FULL_GPIOTE)
        } else {
            None
        };
        if let Some(full) = full {
            count(full, 1);
            return Err(WatcherFull);
        }
        // Output pins of unwatched keys go HIGH, so a press on one raises its input pin.
        for (col, col_pin) in self.pins.cols.iter_mut().enumerate() {
            if !lists(&watched.outputs, col as u8) {
                col_pin.pin.set_high();
            }
        }
        if watched.slots.is_empty() {
            count(stat::WATCH_IDLE, 1);
            self.pins.wait_for_unwatched_high(&[]).await;
            return Ok(());
        }
        let self_clocked = slots == 1;
        let enable = if self_clocked {
            self.wiring.link_self_clocked::<R>()
        } else {
            self.wiring.link::<R>(&watched)
        }
        .inspect_err(|_| count(stat::FULL_PPI, 1))?;
        let (watch_stat, ms_stat) = match (slots, windows) {
            (1, _) => (stat::WATCH_SINGLE, stat::MS_SINGLE),
            (_, 1) => (stat::WATCH_COLUMN, stat::MS_COLUMN),
            _ => (stat::WATCH_COLUMNS, stat::MS_COLUMNS),
        };
        count(watch_stat, 1);

        let clock = self.clock.stopped();
        let counting = Counting::start(if self_clocked { &[] } else { R::COUNTERS }, &watched.slots);
        let sampling = Sampling::start::<R>(&mut self.pins, &mut self.wiring, &watched, clock, enable);
        let slept_at = Instant::now();
        // The hardware sees bounces but can't time a steady press, so wake when the earliest press debounce ends.
        let press_debounce_end = (watched.slots.iter())
            .filter_map(|slot| match slot.key {
                WatchedKey::Pressing(left) => Some(left),
                WatchedKey::Held | WatchedKey::Releasing(_) => None,
            })
            .min()
            .map(|left| slept_at + Duration::from_millis(left.into()));
        let (woke_at, rtc_count) = sampling.sleep(&counting, press_debounce_end).await;

        // Read the samples back. The PPI loop gave the pins back to GPIO: the watched output pins are LOW
        // again, the unwatched ones still HIGH, so an input pin that reads high is held by an unwatched key,
        // which hides the edges of the watched keys on it.
        // Only the sleep counts, not the setup before it, so a press debounce never ends early.
        count(ms_stat, (woke_at - slept_at).as_millis() as u32);
        let slept = (woke_at - slept_at).as_millis().min(DEBOUNCE_MS.into()) as u8;
        for (i, slot) in watched.slots.iter().enumerate() {
            let masked = self.pins.rows[slot.pos.row as usize].pin.is_high();
            let (absent_ticks, hit_first_absence) = if self_clocked {
                SelfClock::read(slot.key, rtc_count, Wiring::gpiote::<R>(1))
            } else {
                let counter = counting.started(i);
                (
                    counter.absent_cycles() * WindowClock::CYCLE_TICKS,
                    counter.hit_first_absence(),
                )
            };
            let time_left = match slot.key {
                // Whole milliseconds, rounded down, so a release debounce never ends early. The CPU wakes on
                // a confirmed release, so the count stays small.
                WatchedKey::Held | WatchedKey::Releasing(_) => (absent_ticks > 0).then(|| {
                    let absent_ms = (absent_ticks as u64 * 1000 / 32_768) as u32;
                    (DEBOUNCE_MS as u32).saturating_sub(absent_ms) as u8
                }),
                // A missed edge is a bounce, which restarts the press debounce, unless the input pin is
                // masked.
                WatchedKey::Pressing(_) if hit_first_absence && !masked => Some(DEBOUNCE_MS),
                WatchedKey::Pressing(left) => Some(left.saturating_sub(slept)),
            };
            keys.set_time_left(slot.pos, time_left);
        }
        Ok(())
    }
}

/// How the PPI loop of a watch starts: by enabling the group of its first window, or its channels directly
/// when it has only one window.
#[derive(Clone, Copy)]
enum Enable {
    Group(PpiGroup),
    Channels(u32),
}

/// The PPI loop sampling the watched keys while the CPU sleeps. It holds the pins, so nothing else drives them
/// while GPIOTE controls them, the [`Wiring`], so nothing links a running channel, and RTC2 while it runs.
/// Dropping it stops the loop and RTC2 and gives the pins back to GPIO.
#[must_use]
struct Sampling<'s, const ROW: usize, const COL: usize> {
    pins: &'s mut MatrixPins<ROW, COL>,
    _wiring: &'s mut Wiring,
    watched: &'s Watched,
    /// The masks and EGU of the driver's peripherals, to release them.
    ppi_channels: u32,
    gpiote_channels: u32,
    egu: Option<Egu>,
    _clock: RunningClock<'s>,
}

impl<'s, const ROW: usize, const COL: usize> Sampling<'s, ROW, COL> {
    /// Hand the pins to GPIOTE and start the loop the [`Wiring`] linked.
    fn start<R: PpiResources>(
        pins: &'s mut MatrixPins<ROW, COL>,
        wiring: &'s mut Wiring,
        watched: &'s Watched,
        clock: StoppedClock<'s>,
        enable: Enable,
    ) -> Self {
        let windows = watched.outputs.len();
        for (g, &col) in watched.outputs.iter().enumerate() {
            Wiring::gpiote::<R>(g).pulse(&pins.cols[col as usize]);
        }
        for (i, &row) in watched.inputs.iter().enumerate() {
            let sense = Wiring::gpiote::<R>(windows + i);
            sense.sense(&pins.rows[row as usize]);
            // A self-clocked key reads whether it was present at all during the watch from its event.
            sense.event_in().write_value(0);
        }
        // Wake on any input edge that no watched key explains.
        if let Some(egu) = R::EGU
            && windows > 1
        {
            egu.regs.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
            egu.regs.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
        }

        // Start the first window by hand: the PPI loop starts every later window from the one before. Its pulse
        // comes at the end of the cycle, so the first sample of every key is about a cycle after the CPU's scan.
        let clock = match watched.slots[..] {
            [slot] => clock.start_self_clocked(slot.key),
            _ => clock.start(windows),
        };
        match enable {
            Enable::Group(group) => group.task_enable().write_value(1),
            Enable::Channels(channels) => pac::PPI.chenset().write(|w| w.0 = channels),
        }
        Self {
            pins,
            _wiring: wiring,
            watched,
            ppi_channels: R::PPI_CHANNELS,
            gpiote_channels: R::GPIOTE_CHANNELS,
            egu: R::EGU,
            _clock: clock,
        }
    }

    /// Sleep until a watched key may have changed, another key is pressed or `deadline` passes. Return when it
    /// woke and, for a single key, RTC2's count then.
    async fn sleep(self, counting: &Counting, deadline: Option<Instant>) -> (Instant, u32) {
        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            // The interrupts only wake the task; their events stay set.
            let woke = match self.watched.slots[..] {
                [slot] => SelfClock::woke(slot.key),
                ref slots => {
                    self.egu
                        .is_some_and(|egu| egu.regs.events_triggered(EGU_UNKNOWN_KEY).read() != 0)
                        || counting.woke(slots)
                }
            };
            if woke { Poll::Ready(()) } else { Poll::Pending }
        });
        // A press of an unwatched key raises its input pin, as its output pin is HIGH.
        let unwatched_press = self.pins.wait_for_unwatched_high(&self.watched.inputs);
        let deadline = match deadline {
            Some(at) => Either::Left(Timer::at(at)),
            None => Either::Right(pending()),
        };
        count(
            match select3(interrupt, unwatched_press, deadline).await {
                Either3::First(_) => stat::WAKE_HW,
                Either3::Second(_) => stat::WAKE_PRESS,
                Either3::Third(_) => stat::WAKE_DEADLINE,
            },
            1,
        );
        // Reading a running RTC can fire a COMPARE event twice (anomaly 179), which would COUNT a present key as
        // absent, so read it only when it counts a single key.
        let count = match self.watched.slots[..] {
            [_] => pac::RTC2.counter().read().counter(),
            _ => 0,
        };
        (Instant::now(), count)
    }
}

impl<const ROW: usize, const COL: usize> Drop for Sampling<'_, ROW, COL> {
    fn drop(&mut self) {
        // Disabling the links stops the loop at once. The counters keep their values.
        pac::PPI.chenclr().write(|w| w.0 = self.ppi_channels);
        // Clear RTC2 with the stop, so the next watch writes its compares at a count of 0.
        let rtc = pac::RTC2;
        rtc.tasks_stop().write_value(1);
        rtc.tasks_clear().write_value(1);
        rtc.intenclr().write(|w| {
            w.set_compare(SelfClock::CC_FIRST_ABSENCE, true);
            w.set_compare(SelfClock::CC_CONFIRMED_ABSENCE, true);
        });
        if let Some(egu) = self.egu {
            egu.regs.intenclr().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
        }
        // Released GPIOTE channels give their pins back to GPIO, which drives the watched output pins LOW.
        for ch in (0..32).filter(|ch| self.gpiote_channels >> ch & 1 != 0) {
            GpioteChannel(ch).release();
        }
    }
}

/// The keys of a watch, one slot each, and the indices of the output and input pins they use, in first-seen order.
/// Output pin `outputs[g]` gets window `g` and the `g`th GPIOTE channel; input pin `inputs[i]` the GPIOTE channel
/// after those of the output pins.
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

/// The number of the `n`th set bit in `mask`.
fn nth_bit(mut mask: u32, n: usize) -> usize {
    for _ in 0..n {
        mask &= mask - 1;
    }
    mask.trailing_zeros() as usize
}

/// EGU event that hands the PPI loop to the next output pin.
const EGU_NEXT_WINDOW: usize = 0;
/// EGU event for an input edge in a window where no watched key explains it.
const EGU_UNKNOWN_KEY: usize = 1;

/// The right to link the driver's PPI channels and groups.
struct Wiring;

impl Wiring {
    /// The `n`th of the driver's GPIOTE channels.
    #[inline(always)]
    fn gpiote<R: PpiResources>(n: usize) -> GpioteChannel {
        GpioteChannel(nth_bit(R::GPIOTE_CHANNELS, n))
    }

    /// Link the PPI loop of a single key: the compare starts the pulse, and the key's input edge ends it and
    /// restarts RTC2.
    fn link_self_clocked<R: PpiResources>(&mut self) -> Result<Enable, WatcherFull> {
        let (pulse, sense) = (Self::gpiote::<R>(0), Self::gpiote::<R>(1));
        let (start, edge) = (nth_bit(R::PPI_CHANNELS, 0), nth_bit(R::PPI_CHANNELS, 1));
        let rtc = pac::RTC2;
        connect(
            start,
            rtc.events_compare(SelfClock::CC_PULSE_START),
            pulse.task_set(),
            None,
        );
        connect(edge, sense.event_in(), pulse.task_clr(), Some(rtc.tasks_clear()));
        Ok(Enable::Channels(1 << start | 1 << edge))
    }

    /// Link the PPI loop for keys that count in TIMERs. Fails if the links need more PPI channels than the driver
    /// owns.
    fn link<R: PpiResources>(&mut self, watched: &Watched) -> Result<Enable, WatcherFull> {
        let rtc = pac::RTC2;
        let windows = watched.outputs.len();
        let mut free = R::PPI_CHANNELS;
        let window_of = |g: usize| Window {
            pulse: Self::gpiote::<R>(g),
            group: PpiGroup(nth_bit(R::PPI_GROUPS, g)),
        };
        // Several windows end on an EGU event, which the caller checked the driver has. RTC events are
        // synchronised from the 32 kHz domain, so the group chain runs on an EGU event instead. The short windows
        // share one link, in each of their groups: when a group enables the next one and disables itself at
        // once, the enable wins for a link in both (nRF52840 PS, PPI).
        let egu = R::EGU.map(|egu| egu.regs);
        let short_end = free.trailing_zeros() as usize;
        if let Some(egu) = egu
            && windows > 1
        {
            free &= free - 1;
            connect(
                short_end,
                rtc.events_compare(WindowClock::CC_SHORT_END),
                egu.tasks_trigger(EGU_NEXT_WINDOW),
                Some(rtc.tasks_clear()),
            );
        }

        let mut all_links = 0;
        for (g, &col) in watched.outputs.iter().enumerate() {
            let window = window_of(g);
            // Connect the next free channel in this window. With several windows it joins the window's PPI group,
            // which is enabled only during the window.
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

            // Pulse start, one tick before the window ends. The first window takes the rest of the cycle, so all
            // pulses fall at the end of it, and it ends on compares of its own.
            let pulse_start = if g == 0 {
                WindowClock::CC_LONG_PULSE
            } else {
                WindowClock::CC_SHORT_PULSE
            };
            link(rtc.events_compare(pulse_start), window.pulse.task_set(), None)?;

            // Pulse end, with the window: drive the output pin LOW and COUNT every watched key on it, two tasks
            // per link. An input edge during the pulse has already cleared a present key's counter, so COUNT
            // leaves it at 1. A single window ends on its compare and restarts RTC2 itself; several hand over
            // through EGU.
            let mut tasks = Vec::<Reg<u32, W>, { MAX_SLOTS + 2 }>::new();
            tasks.push(window.pulse.task_clr()).ok();
            let pulse_end = match egu {
                Some(egu) if windows > 1 => {
                    if g == 0 {
                        link(
                            rtc.events_compare(WindowClock::CC_LONG_END),
                            egu.tasks_trigger(EGU_NEXT_WINDOW),
                            Some(rtc.tasks_clear()),
                        )?;
                    }
                    egu.events_triggered(EGU_NEXT_WINDOW)
                }
                _ => {
                    tasks.push(rtc.tasks_clear()).ok();
                    rtc.events_compare(WindowClock::CC_LONG_END)
                }
            };
            for (counter, slot) in R::COUNTERS.iter().zip(&watched.slots) {
                if slot.pos.col == col {
                    tasks.push(counter.timer.tasks_count()).ok();
                }
            }
            for pair in tasks.chunks(2) {
                link(pulse_end, pair[0], pair.get(1).copied())?;
            }

            // Next window: hand over to the next output pin. A group's channels don't fire on the event that
            // enables them (hardware assumption H1).
            if let Some(egu) = egu
                && windows > 1
            {
                let next = window_of((g + 1) % windows);
                link(
                    egu.events_triggered(EGU_NEXT_WINDOW),
                    next.group.task_enable(),
                    Some(window.group.task_disable()),
                )?;
            }

            // Input edges: CLEAR the counter of the watched key at this output and input pin. Any other edge
            // means a key in the rectangle of the watched keys was pressed, so wake.
            for (i, &row) in watched.inputs.iter().enumerate() {
                let slot = (R::COUNTERS.iter().zip(&watched.slots)).find(|(_, slot)| slot.pos == KeyPos { row, col });
                let task = match (slot, egu) {
                    (Some((counter, _)), _) => counter.timer.tasks_clear(),
                    (None, Some(egu)) => egu.tasks_trigger(EGU_UNKNOWN_KEY),
                    // One window has a watched key on every watched input pin.
                    (None, None) => return Err(WatcherFull),
                };
                link(Self::gpiote::<R>(windows + i).event_in(), task, None)?;
            }
            // The groups of unused windows keep their old channels, but no link enables them.
            if windows > 1 {
                window.group.set(links);
            }
            all_links |= links;
        }
        Ok(if windows > 1 {
            Enable::Group(window_of(0).group)
        } else {
            Enable::Channels(all_links)
        })
    }
}

/// Connect PPI channel `ch`: `event` triggers `task`, and `fork` through the channel's fork. A channel connects
/// two registers by their fixed addresses.
fn connect(ch: usize, event: Reg<u32, RW>, task: Reg<u32, W>, fork: Option<Reg<u32, W>>) {
    let ppi = pac::PPI;
    ppi.ch(ch).eep().write_value(event.as_ptr() as u32);
    ppi.ch(ch).tep().write_value(task.as_ptr() as u32);
    ppi.fork(ch)
        .tep()
        .write_value(fork.map_or(0, |fork| fork.as_ptr() as u32));
}

/// RTC2 as the counter of a single watched key. The key's input edge clears RTC2, so its count is the time since
/// the pulse in which the key was last present. It reuses the compares of the short windows, which a single
/// window doesn't have.
struct SelfClock;

impl SelfClock {
    /// Compare that starts the pulse: the cycle, as a PPI-triggered CLEAR lands one tick late.
    const CC_PULSE_START: usize = WindowClock::CC_LONG_PULSE;
    const PULSE_START: u32 = WindowClock::CYCLE_TICKS - 1;
    /// Compare that fires once the key missed its pulse. The edge's CLEAR lands one tick after the pulse start
    /// at the latest, so the count of a present key never reaches it.
    const CC_FIRST_ABSENCE: usize = WindowClock::CC_SHORT_END;
    const FIRST_ABSENCE: u32 = Self::PULSE_START + 2;
    /// Compare that fires once the key has been absent for the rest of its release debounce. It only wakes the
    /// CPU, which reads the count: if the key bounced since the watch started, the debounce restarted and isn't
    /// over yet.
    const CC_CONFIRMED_ABSENCE: usize = WindowClock::CC_LONG_END;

    /// The absent time of `key` in RTC2 ticks, `count` being RTC2's count at the wake, and whether it hit its
    /// first absence. It counts from the watch start until `sense` saw the key, and from its last pulse after.
    fn read(key: WatchedKey, count: u32, sense: GpioteChannel) -> (u32, bool) {
        let since_pulse = count.saturating_sub(Self::PULSE_START);
        let seen = sense.event_in().read() != 0;
        let hit_first_absence = pac::RTC2.events_compare(Self::CC_FIRST_ABSENCE).read() != 0;
        (Self::absent_before(key, seen) + since_pulse, hit_first_absence)
    }

    /// The release debounce, rounded up.
    const DEBOUNCE_TICKS: u32 = (DEBOUNCE_MS as u32 * 32_768).div_ceil(1000);

    /// The ticks `key` was absent before the watch, rounded down, unless it was `seen` during the watch.
    fn absent_before(key: WatchedKey, seen: bool) -> u32 {
        match key {
            WatchedKey::Releasing(left) if !seen => (DEBOUNCE_MS - left) as u32 * 32_768 / 1000,
            WatchedKey::Releasing(_) | WatchedKey::Held | WatchedKey::Pressing(_) => 0,
        }
    }

    /// A wake that [`StoppedClock::start_self_clocked`] armed for `key` fired. Reading a running RTC can fire a
    /// COMPARE event twice (anomaly 179), which only repeats a pulse start or a wake here.
    fn woke(key: WatchedKey) -> bool {
        let rtc = pac::RTC2;
        (key.active() && rtc.events_compare(Self::CC_FIRST_ABSENCE).read() != 0)
            || (key.pressed() && rtc.events_compare(Self::CC_CONFIRMED_ABSENCE).read() != 0)
    }
}

/// A watched key's TIMER in low-power counter mode. Its value is 1 after a cycle in which the key was
/// present, and `n + 1` after `n` cycles without it.
#[derive(Clone, Copy)]
pub struct Counter {
    timer: pac::timer::Timer,
    irq: Interrupt,
}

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
struct Counting {
    counters: &'static [Counter],
}

impl Counting {
    /// Start counter `i` for slot `i`: a release debounce continues where it left off, a press debounce starts at
    /// "present". Wake on a key that reads pressed at its first absence: a bounce, the start of a release, or
    /// another key masking its input pin. Wake on a key reported pressed at its confirmed release.
    fn start(counters: &'static [Counter], slots: &[Slot]) -> Self {
        for (counter, slot) in counters.iter().zip(slots) {
            let timer = counter.timer;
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
        Self { counters }
    }

    /// The counter of slot `i`.
    fn started(&self, i: usize) -> Started<'_> {
        Started(self.counters[i], PhantomData)
    }

    /// A wake armed in [`Counting::start`] for the `slots` fired.
    fn woke(&self, slots: &[Slot]) -> bool {
        slots.iter().enumerate().any(|(i, slot)| {
            let counter = self.started(i);
            (slot.key.active() && counter.hit_first_absence())
                || (slot.key.pressed() && counter.hit_confirmed_absence())
        })
    }
}

impl Drop for Counting {
    /// Shut every counter down. SHUTDOWN does nothing to a TIMER that didn't start.
    fn drop(&mut self) {
        for counter in self.counters {
            counter.timer.intenclr().write(|w| {
                w.set_compare(Counter::CC_FIRST_ABSENCE, true);
                w.set_compare(Counter::CC_CONFIRMED_ABSENCE, true);
            });
            counter.timer.tasks_shutdown().write_value(1);
        }
    }
}

/// A counter while it counts, so it can be read.
#[derive(Clone, Copy)]
struct Started<'a>(Counter, PhantomData<&'a Counting>);

impl Started<'_> {
    /// Cycles the key has been absent since it was last present.
    fn absent_cycles(self) -> u32 {
        let timer = self.0.timer;
        timer.tasks_capture(Counter::CC_CAPTURE).write_value(1);
        timer.cc(Counter::CC_CAPTURE).read().saturating_sub(1)
    }

    /// The key missed a cycle since the watch started.
    fn hit_first_absence(self) -> bool {
        self.0.timer.events_compare(Counter::CC_FIRST_ABSENCE).read() != 0
    }

    /// The key missed a debounce time of cycles in a row: its release is confirmed.
    fn hit_confirmed_absence(self) -> bool {
        self.0.timer.events_compare(Counter::CC_CONFIRMED_ABSENCE).read() != 0
    }
}

/// RTC2, which times the windows of the PPI loop. It runs only during a watch: a CPU access to a running RTC can
/// fire a COMPARE event twice (nRF52840 anomaly 179), which would COUNT a present key as absent. So only a
/// [`StoppedClock`] writes RTC2, and [`Sampling`] only stops a [`RunningClock`]. The driver owns RTC2 through its
/// [`PpiPeripherals`].
struct WindowClock;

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
    /// Each window after the first lasts 3 ticks: the compares at 1 (pulse start) and 2 (end), and the tick the
    /// RTC CLEAR lands one late.
    const SHORT_WINDOW_TICKS: u32 = 3;
    /// The first window lasts at least 4 ticks: the CPU writes its compares at a count of 0, and a compare written
    /// as the count or the count + 1 may not fire.
    const MIN_LONG_WINDOW_TICKS: u32 = 4;
    /// The output pins whose windows fit in a cycle.
    const MAX_WINDOWS: usize =
        ((Self::CYCLE_TICKS - Self::MIN_LONG_WINDOW_TICKS) / Self::SHORT_WINDOW_TICKS + 1) as usize;
    const CC_SHORT_PULSE: usize = 0;
    const CC_SHORT_END: usize = 1;
    const CC_LONG_PULSE: usize = 2;
    const CC_LONG_END: usize = 3;
    /// RTC2 STOP, CLEAR and START take effect up to ~46 µs late, so wait 62 µs at 64 MHz after the STOP.
    const TASK_DELAY_CYCLES: u32 = 62 * 64;

    fn new() -> Self {
        let rtc = pac::RTC2;
        rtc.prescaler().write(|w| w.set_prescaler(0));
        rtc.evtenset().write(|w| {
            for cc in 0..4 {
                w.set_compare(cc, true);
            }
        });
        Self
    }

    /// Wait until the STOP of the last watch has taken effect.
    fn stopped(&mut self) -> StoppedClock<'_> {
        cortex_m::asm::delay(Self::TASK_DELAY_CYCLES);
        StoppedClock(PhantomData)
    }
}

/// RTC2 while stopped, at a count of 0, so the CPU may write it.
struct StoppedClock<'a>(PhantomData<&'a mut WindowClock>);

impl<'a> StoppedClock<'a> {
    /// Start the cycle for `windows` output pins: window 0 takes what the others leave of it.
    fn start(self, windows: usize) -> RunningClock<'a> {
        let long_end = WindowClock::CYCLE_TICKS - WindowClock::SHORT_WINDOW_TICKS * (windows as u32 - 1) - 1;
        let rtc = pac::RTC2;
        rtc.cc(WindowClock::CC_SHORT_PULSE)
            .write(|w| w.set_compare(WindowClock::SHORT_WINDOW_TICKS - 2));
        rtc.cc(WindowClock::CC_SHORT_END)
            .write(|w| w.set_compare(WindowClock::SHORT_WINDOW_TICKS - 1));
        rtc.cc(WindowClock::CC_LONG_END).write(|w| w.set_compare(long_end));
        rtc.cc(WindowClock::CC_LONG_PULSE)
            .write(|w| w.set_compare(long_end - 1));
        rtc.tasks_start().write_value(1);
        RunningClock(PhantomData)
    }

    /// Start RTC2 as the counter of the single watched `key`, and wake on the [`SelfClock`] compares that
    /// matter for it.
    fn start_self_clocked(self, key: WatchedKey) -> RunningClock<'a> {
        let rtc = pac::RTC2;
        // The release debounce in ticks, rounded up, less what [`SelfClock::read`] counts from before the watch,
        // so the count reads a whole debounce at the wake.
        let confirmed = SelfClock::PULSE_START + SelfClock::DEBOUNCE_TICKS - SelfClock::absent_before(key, false);
        rtc.cc(SelfClock::CC_PULSE_START)
            .write(|w| w.set_compare(SelfClock::PULSE_START));
        rtc.cc(SelfClock::CC_FIRST_ABSENCE)
            .write(|w| w.set_compare(SelfClock::FIRST_ABSENCE));
        rtc.cc(SelfClock::CC_CONFIRMED_ABSENCE)
            .write(|w| w.set_compare(confirmed));
        for cc in [SelfClock::CC_FIRST_ABSENCE, SelfClock::CC_CONFIRMED_ABSENCE] {
            rtc.events_compare(cc).write_value(0);
        }
        rtc.intenset().write(|w| {
            w.set_compare(SelfClock::CC_FIRST_ABSENCE, key.active());
            w.set_compare(SelfClock::CC_CONFIRMED_ABSENCE, key.pressed());
        });
        rtc.tasks_start().write_value(1);
        RunningClock(PhantomData)
    }
}

/// RTC2 while it runs, so the CPU leaves it alone.
struct RunningClock<'a>(PhantomData<&'a mut WindowClock>);

#[derive(Clone, Copy)]
struct GpioteChannel(usize);

impl GpioteChannel {
    /// Drive `pin` from this channel's tasks, starting LOW.
    fn pulse(self, pin: &PpiOutputPin) {
        pac::GPIOTE.config(self.0).write(|w| {
            w.set_mode(GpioteMode::Task);
            w.set_psel(pin.id % 32);
            w.set_port(pin.id >= 32);
            w.set_polarity(Polarity::None);
            w.set_outinit(Outinit::Low);
        });
    }

    /// Fire this channel's event when `pin` rises.
    fn sense(self, pin: &PpiInputPin) {
        pac::GPIOTE.config(self.0).write(|w| {
            w.set_mode(GpioteMode::Event);
            w.set_psel(pin.id % 32);
            w.set_port(pin.id >= 32);
            w.set_polarity(Polarity::LoToHi);
        });
    }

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

#[derive(Clone, Copy)]
struct PpiGroup(usize);

impl PpiGroup {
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

/// The GPIOTE channel that pulses a window's output pin, and the PPI group that enables the window's links.
#[derive(Clone, Copy)]
struct Window {
    pulse: GpioteChannel,
    group: PpiGroup,
}

/// Peripherals the driver drives through their registers. Owning them keeps other drivers off them. Each of
/// `gpiote_channels`, `ppi_groups` and `ppi_channels` is a tuple of any of their kind, `timers` a tuple of any of
/// TIMER1–4, and `egu` one of EGU1–5 or `()`. The tuples may be empty, `()`.
pub struct PpiPeripherals<T, X, G, P, E> {
    pub rtc: Peri<'static, peripherals::RTC2>,
    pub egu: E,
    pub timers: T,
    pub gpiote_channels: X,
    pub ppi_groups: G,
    pub ppi_channels: P,
}

/// The peripherals a [`PpiMatrixDriver`] owns, as constants.
pub trait PpiResources {
    const COUNTERS: &'static [Counter];
    const GPIOTE_CHANNELS: u32;
    const PPI_GROUPS: u32;
    const PPI_CHANNELS: u32;
    const EGU: Option<Egu>;
}

impl<T, X, G, P, E> PpiResources for PpiPeripherals<T, X, G, P, E>
where
    T: CounterTimers,
    X: Numbers<GpioteChannelKind>,
    G: Numbers<PpiGroupKind>,
    P: Numbers<PpiChannelKind>,
    E: WakeEgu,
{
    const COUNTERS: &'static [Counter] = T::COUNTERS;
    const GPIOTE_CHANNELS: u32 = X::MASK;
    const PPI_GROUPS: u32 = G::MASK;
    const PPI_CHANNELS: u32 = P::MASK;
    const EGU: Option<Egu> = E::EGU;
}

/// The interrupts `I` binds every peripheral that wakes the CPU to [`PpiInterruptHandler`]: RTC2, the TIMERs
/// and the EGU.
pub trait PpiInterrupts<I> {}

impl<I, T, X, G, P, E> PpiInterrupts<I> for PpiPeripherals<T, X, G, P, E>
where
    T: CounterInterrupts<I>,
    E: EguInterrupt<I>,
    I: Binding<typelevel::RTC2, PpiInterruptHandler>,
{
}

pub enum GpioteChannelKind {}
pub enum PpiChannelKind {}
pub enum PpiGroupKind {}

/// A peripheral of kind `K` with its number.
pub trait Numbered<K>: PeripheralType {
    const NUMBER: u8;
}

/// A tuple of peripherals of kind `K`, as a mask of their numbers.
pub trait Numbers<K> {
    const MASK: u32;
}

/// A TIMER that counts a watched key.
pub trait CounterTimer: PeripheralType {
    const COUNTER: Counter;
    type Interrupt: typelevel::Interrupt;
}

/// A tuple of [`CounterTimer`]s.
pub trait CounterTimers {
    const COUNTERS: &'static [Counter];
}

/// The interrupts `I` bind every TIMER of a tuple of [`CounterTimer`]s.
pub trait CounterInterrupts<I> {}

/// An EGU, which chains the windows of several output pins and wakes the CPU on an unexplained input edge.
#[derive(Clone, Copy)]
pub struct Egu {
    regs: pac::egu::Egu,
    irq: Interrupt,
}

/// One of EGU1–5.
pub trait EguInstance: PeripheralType {
    const EGU: Egu;
    type Interrupt: typelevel::Interrupt;
}

/// An EGU for the driver, or `()` for none.
pub trait WakeEgu {
    const EGU: Option<Egu>;
}

impl WakeEgu for () {
    const EGU: Option<Egu> = None;
}

impl<E: EguInstance> WakeEgu for Peri<'static, E> {
    const EGU: Option<Egu> = Some(E::EGU);
}

/// The interrupts `I` bind the EGU, if there is one.
pub trait EguInterrupt<I> {}

impl<I> EguInterrupt<I> for () {}

impl<I, E: EguInstance> EguInterrupt<I> for Peri<'static, E>
where
    PpiInterruptHandler: Handler<E::Interrupt>,
    I: Binding<E::Interrupt, PpiInterruptHandler>,
{
}

impl<K> Numbers<K> for () {
    const MASK: u32 = 0;
}

impl CounterTimers for () {
    const COUNTERS: &'static [Counter] = &[];
}

impl<I> CounterInterrupts<I> for () {}

macro_rules! peripheral_tuple {
    ($($P:ident),+) => {
        impl<K, $($P: Numbered<K>),+> Numbers<K> for ($(Peri<'static, $P>,)+) {
            const MASK: u32 = 0 $(| 1 << <$P as Numbered<K>>::NUMBER)+;
        }

        impl<$($P: CounterTimer),+> CounterTimers for ($(Peri<'static, $P>,)+) {
            const COUNTERS: &'static [Counter] = &[$($P::COUNTER),+];
        }

        impl<I, $($P: CounterTimer),+> CounterInterrupts<I> for ($(Peri<'static, $P>,)+)
        where
            $(PpiInterruptHandler: Handler<$P::Interrupt>, I: Binding<$P::Interrupt, PpiInterruptHandler>,)+
        {
        }
    };
}

/// Implement the tuple traits for every length up to the number of identifiers.
macro_rules! peripheral_tuples {
    ($P:ident) => {
        peripheral_tuple!($P);
    };
    ($P:ident, $($rest:ident),+) => {
        peripheral_tuple!($P, $($rest),+);
        peripheral_tuples!($($rest),+);
    };
}

peripheral_tuples!(
    P0, P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11, P12, P13, P14, P15, P16, P17, P18, P19
);

macro_rules! numbered {
    ($kind:ty: $($p:ident $n:literal),+) => {
        $(
            impl Numbered<$kind> for peripherals::$p {
                const NUMBER: u8 = $n;
            }
        )+
    };
}

numbered!(GpioteChannelKind:
    GPIOTE_CH0 0, GPIOTE_CH1 1, GPIOTE_CH2 2, GPIOTE_CH3 3, GPIOTE_CH4 4, GPIOTE_CH5 5, GPIOTE_CH6 6, GPIOTE_CH7 7
);
numbered!(PpiGroupKind:
    PPI_GROUP0 0, PPI_GROUP1 1, PPI_GROUP2 2, PPI_GROUP3 3, PPI_GROUP4 4, PPI_GROUP5 5
);
numbered!(PpiChannelKind:
    PPI_CH0 0, PPI_CH1 1, PPI_CH2 2, PPI_CH3 3, PPI_CH4 4, PPI_CH5 5, PPI_CH6 6, PPI_CH7 7, PPI_CH8 8, PPI_CH9 9,
    PPI_CH10 10, PPI_CH11 11, PPI_CH12 12, PPI_CH13 13, PPI_CH14 14, PPI_CH15 15, PPI_CH16 16, PPI_CH17 17,
    PPI_CH18 18, PPI_CH19 19
);

static WAKER: AtomicWaker = AtomicWaker::new();

/// Wakes the matrix from RTC2, the counter TIMERs and the EGU. Each interrupt only wakes the task: the handler
/// disables it, and its events stay set for the task to read.
pub struct PpiInterruptHandler;

impl Handler<typelevel::RTC2> for PpiInterruptHandler {
    unsafe fn on_interrupt() {
        let rtc = pac::RTC2;
        rtc.intenclr().write(|w| w.0 = u32::MAX);
        // Let the write land before returning, so the interrupt doesn't fire again.
        rtc.intenclr().read();
        WAKER.wake();
    }
}

macro_rules! counter_timers {
    ($($timer:ident),+) => {
        $(
            impl CounterTimer for peripherals::$timer {
                const COUNTER: Counter = Counter { timer: pac::$timer, irq: Interrupt::$timer };
                type Interrupt = typelevel::$timer;
            }

            impl Handler<typelevel::$timer> for PpiInterruptHandler {
                unsafe fn on_interrupt() {
                    pac::$timer.intenclr().write(|w| w.0 = u32::MAX);
                    pac::$timer.intenclr().read();
                    WAKER.wake();
                }
            }
        )+
    };
}

counter_timers!(TIMER1, TIMER2, TIMER3, TIMER4);

macro_rules! wake_egus {
    ($($egu:ident $irq:ident),+) => {
        $(
            impl EguInstance for peripherals::$egu {
                const EGU: Egu = Egu { regs: pac::$egu, irq: Interrupt::$irq };
                type Interrupt = typelevel::$irq;
            }

            impl Handler<typelevel::$irq> for PpiInterruptHandler {
                unsafe fn on_interrupt() {
                    pac::$egu.intenclr().write(|w| w.0 = u32::MAX);
                    pac::$egu.intenclr().read();
                    WAKER.wake();
                }
            }
        )+
    };
}

wake_egus!(EGU1 EGU1_SWI1, EGU2 EGU2_SWI2, EGU3 EGU3_SWI3, EGU4 EGU4_SWI4, EGU5 EGU5_SWI5);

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
}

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
}
