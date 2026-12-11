//! nRF52840 [`WatchedMatrixDriver`] for col2row matrices that samples the watched keys with PPI, so the CPU
//! sleeps while keys are held.
//!
//! Terms used throughout:
//! - **Output pin**: a column, driven HIGH to scan it. **Input pin**: a row, with a pull-down.
//! - **Slot**: the index of a watched key. Slot `i` counts in counter `i`.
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
//! [`PpiPeripherals`]. It turns each into a handle when it is built, so it only writes registers it owns, and
//! the handles' types keep the hardware's rules:
//! - The CPU writes RTC2 only while it is stopped ([`WindowClock`], nRF52840 anomaly 179).
//! - A TIMER is read only while started, and every started TIMER is shut down ([`Counting`], nRF52 anomaly 78).
//! - A PPI channel is linked only while it is disabled, and a watch undoes its links and groups ([`PpiLoop`]).

use core::future::{pending, poll_fn};
use core::iter::once;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_futures::select::{select_array, select3};
use embassy_nrf::gpio::{Input, InterruptHandler as GpioInterruptHandler, Level, Output, OutputDrive, Pin, Pull};
use embassy_nrf::gpiote::GpiotePin;
use embassy_nrf::interrupt::Priority;
use embassy_nrf::interrupt::typelevel::{self, Binding, Handler, Interrupt as _};
use embassy_nrf::mode::Async;
use embassy_nrf::pac::common::{RW, Reg, W};
use embassy_nrf::pac::gpiote::vals::{Mode as GpioteMode, Outinit, Polarity};
use embassy_nrf::{Peri, gpiote, pac, peripherals, ppi, timer};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};
use frunk::hlist::{HFoldLeftable, HList};
use frunk::{Func, Generic, Poly, into_generic};
use futures::future::Either;
use heapless::Vec;

use super::{DEBOUNCE_MS, KeySet, KeyWatcher, WatchedKey, WatchedMatrixDriver, WatcherFull};
use crate::event::KeyPos;

#[cfg(feature = "ppi_stats")]
mod stats;

/// One counter per watched key, so as many slots as there are counter TIMERs. Each slot adds at most one output
/// and one input pin, so as many windows and input GPIOTE channels suffice.
const MAX_SLOTS: usize = <<CounterTimers as Generic>::Repr as HList>::LEN;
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
    hardware: Hardware,
    clock: WindowClock,
    ppi_channels: PpiChannels,
    #[cfg(feature = "ppi_stats")]
    stats: stats::Stats,
}

struct MatrixPins<const ROW: usize, const COL: usize> {
    rows: [PpiInputPin; ROW],
    cols: [PpiOutputPin; COL],
}

/// The handles the PPI loop runs on. Window `g` and input pin `i` of a watch use `windows[g]` and
/// `sense_channels[i]`.
struct Hardware {
    counters: [Counter; MAX_SLOTS],
    windows: [Window; MAX_SLOTS],
    sense_channels: [GpioteChannel; MAX_SLOTS],
    /// Held only to own it; the driver reaches its registers through `pac`.
    _egu: Peri<'static, peripherals::EGU1>,
}

impl<const ROW: usize, const COL: usize> PpiMatrixDriver<ROW, COL> {
    pub fn new<I>(
        row_pins: [PpiInputPin; ROW],
        col_pins: [PpiOutputPin; COL],
        peripherals: PpiPeripherals,
        _irq: I,
    ) -> Self
    where
        I: Binding<typelevel::TIMER1, PpiInterruptHandler>
            + Binding<typelevel::TIMER2, PpiInterruptHandler>
            + Binding<typelevel::TIMER3, PpiInterruptHandler>
            + Binding<typelevel::TIMER4, PpiInterruptHandler>
            + Binding<typelevel::EGU1_SWI1, PpiInterruptHandler>,
    {
        let PpiPeripherals {
            rtc,
            egu,
            timers,
            pulse_channels,
            ppi_groups,
            sense_channels,
            ppi_channels,
        } = peripherals;
        typelevel::EGU1_SWI1::set_priority(PRIORITY);
        typelevel::EGU1_SWI1::unpend();
        unsafe { typelevel::EGU1_SWI1::enable() };
        Self {
            pins: MatrixPins {
                rows: row_pins,
                cols: col_pins,
            },
            hardware: Hardware {
                counters: collect(into_generic(timers).map(Poly(IntoCounter::<I>(PhantomData)))),
                // `zip` only takes lists of the same length: each window needs a GPIOTE channel and a PPI group.
                windows: collect(
                    into_generic(pulse_channels)
                        .zip(into_generic(ppi_groups))
                        .map(Poly(IntoWindow)),
                ),
                sense_channels: collect(into_generic(sense_channels).map(Poly(IntoGpioteChannel))),
                _egu: egu,
            },
            clock: WindowClock::new(rtc),
            ppi_channels: PpiChannels(
                into_generic(ppi_channels)
                    .map(Poly(PpiChannelBit))
                    .foldl(|all, bit| all | bit, 0),
            ),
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
        for (col, col_pin) in self.pins.cols.iter_mut().enumerate() {
            // Let the input pins discharge through the pull-downs (< 1 µs) from the previous output pin.
            cortex_m::asm::delay(64);
            // Reading a GPIO takes longer than an input pin needs to rise.
            col_pin.pin.set_high();
            for (row, row_pin) in self.pins.rows.iter().enumerate() {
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
        for col_pin in &mut self.pins.cols {
            col_pin.pin.set_high();
        }
        select_array(self.pins.rows.each_mut().map(|row_pin| row_pin.pin.wait_for_high())).await;
        for col_pin in &mut self.pins.cols {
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
        let slot_pins = SlotPins::of(&slots);
        let ppi_loop = self.ppi_channels.link(&self.hardware, &slots, &slot_pins)?;
        Ok(PpiKeyWatcher {
            pins: &mut self.pins,
            hardware: &self.hardware,
            clock: &mut self.clock,
            ppi_loop,
            slots,
            slot_pins,
            #[cfg(feature = "ppi_stats")]
            stats: &mut self.stats,
        })
    }
}

/// The keys to watch with the PPI loop, one slot each, with the loop linked for them. Dropping it ends the watch:
/// it unlinks the loop and drives the output pins LOW.
pub struct PpiKeyWatcher<'d, const ROW: usize, const COL: usize> {
    pins: &'d mut MatrixPins<ROW, COL>,
    hardware: &'d Hardware,
    clock: &'d mut WindowClock,
    ppi_loop: PpiLoop<'d>,
    slots: Vec<Slot, MAX_SLOTS, u8>,
    slot_pins: SlotPins,
    #[cfg(feature = "ppi_stats")]
    stats: &'d mut stats::Stats,
}

impl<const ROW: usize, const COL: usize> KeyWatcher for PpiKeyWatcher<'_, ROW, COL> {
    async fn watch(self) -> impl IntoIterator<Item = (KeyPos, Option<u8>)> {
        let clock = self.clock.stopped().await;
        // Output pins of unwatched keys stay HIGH, so a press on one raises its input pin.
        for (col, col_pin) in self.pins.cols.iter_mut().enumerate() {
            if !self.slot_pins.outputs.contains(&(col as u8)) {
                col_pin.pin.set_high();
            }
        }
        let counting = Counting::start(&self.hardware.counters, &self.slots);
        let sampling = Sampling::start(self.pins, &self.ppi_loop, &self.slot_pins, clock);
        let slept_at = Instant::now();
        // The hardware sees bounces but can't time a steady press, so wake when the earliest press debounce ends.
        let press_debounce_end = (self.slots.iter())
            .filter_map(|slot| match slot.key {
                WatchedKey::Pressing(left) => Some(left),
                WatchedKey::Held | WatchedKey::Releasing(_) => None,
            })
            .min()
            .map(|left| slept_at + Duration::from_millis(left.into()));
        let woke_at = sampling.sleep(&counting, press_debounce_end).await;
        #[cfg(feature = "ppi_stats")]
        (self.stats).record_sleep(slept_at, press_debounce_end, &counting, self.slot_pins.outputs.len());

        // Read the counters back. The PPI loop gave the pins back to GPIO: the watched output pins are LOW
        // again, the unwatched ones still HIGH, so an input pin that reads high is held by an unwatched key,
        // which hides the edges of the watched keys on it.
        // Only the sleep counts, not the setup before it, so a press debounce never ends early.
        let slept = (woke_at - slept_at).as_millis().min(DEBOUNCE_MS.into()) as u8;
        let time_left = counting.slots().map(|(counter, slot)| {
            let masked = self.pins.rows[slot.pos.row as usize].pin.is_high();
            let time_left = match slot.key {
                WatchedKey::Held | WatchedKey::Releasing(_) => {
                    // A cycle is about 1 ms. The CPU wakes on a confirmed release, so the count stays small.
                    let absent = counter.absent_cycles();
                    (absent > 0).then(|| (DEBOUNCE_MS as u32).saturating_sub(absent) as u8)
                }
                // A missed edge is a bounce, which restarts the press debounce, unless the input pin is
                // masked.
                WatchedKey::Pressing(_) if counter.hit_first_absence() && !masked => {
                    #[cfg(feature = "ppi_stats")]
                    self.stats.record_press_restart();
                    Some(DEBOUNCE_MS)
                }
                WatchedKey::Pressing(left) => Some(left.saturating_sub(slept)),
            };
            (slot.pos, time_left)
        });
        let time_left = time_left.collect::<Vec<_, MAX_SLOTS>>();
        #[cfg(feature = "ppi_stats")]
        self.stats.log_if_due();
        time_left
    }
}

impl<const ROW: usize, const COL: usize> Drop for PpiKeyWatcher<'_, ROW, COL> {
    fn drop(&mut self) {
        for col_pin in &mut self.pins.cols {
            col_pin.pin.set_low();
        }
    }
}

/// The PPI loop sampling the watched keys while the CPU sleeps. It holds the pins, so nothing else drives them
/// while GPIOTE controls them. Dropping it stops the loop and gives the pins back to GPIO.
#[must_use]
struct Sampling<'s, const ROW: usize, const COL: usize> {
    pins: &'s mut MatrixPins<ROW, COL>,
    ppi_loop: &'s PpiLoop<'s>,
    slot_pins: &'s SlotPins,
    /// Stops RTC2 when dropped, after [`Sampling::drop`] has disabled the links.
    _clock: RunningClock<'s>,
}

impl<'s, const ROW: usize, const COL: usize> Sampling<'s, ROW, COL> {
    /// Hand the pins to GPIOTE and start the loop on its links.
    fn start(
        pins: &'s mut MatrixPins<ROW, COL>,
        ppi_loop: &'s PpiLoop<'s>,
        slot_pins: &'s SlotPins,
        clock: StoppedClock<'s>,
    ) -> Self {
        for (window, &col) in ppi_loop.windows.iter().zip(&slot_pins.outputs) {
            window.pulse.pulse(&pins.cols[col as usize]);
        }
        for (input, &row) in ppi_loop.inputs.iter().zip(&slot_pins.inputs) {
            input.sense(&pins.rows[row as usize]);
        }
        // Wake on any input edge that no watched key explains.
        let egu = pac::EGU1;
        egu.events_triggered(EGU_UNKNOWN_KEY).write_value(0);
        egu.intenset().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));

        // Start the first window by hand: the PPI loop starts every later window from the one before.
        let clock = clock.start(ppi_loop.windows.len());
        pac::PPI.chenset().write(|w| w.0 = ppi_loop.always);
        let first = &ppi_loop.windows[0];
        first.group.task_enable().write_value(1);
        first.pulse.task_set().write_value(1);
        Self {
            pins,
            ppi_loop,
            slot_pins,
            _clock: clock,
        }
    }

    /// Sleep until a watched key may have changed, another key is pressed or `deadline` passes, and return when
    /// it woke.
    async fn sleep(self, counting: &Counting<'_>, deadline: Option<Instant>) -> Instant {
        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            // The interrupts only wake the task; their events stay set.
            if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 || counting.woke() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // A press of an unwatched key raises its input pin, as its output pin is HIGH. The watched input
        // pins pulse every cycle, so their futures never complete. `each_mut` hands out the pins in row
        // order.
        let watched = &self.slot_pins.inputs;
        let mut row = 0;
        let unwatched_press = select_array(self.pins.rows.each_mut().map(|row_pin| {
            let is_watched = watched.contains(&row);
            row += 1;
            if is_watched {
                Either::Left(pending())
            } else {
                Either::Right(row_pin.pin.wait_for_high())
            }
        }));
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
        pac::PPI.chenclr().write(|w| w.0 = self.ppi_loop.linked);
        pac::EGU1.intenclr().write(|w| w.set_triggered(EGU_UNKNOWN_KEY, true));
        // Released GPIOTE channels give their pins back to GPIO, which drives the watched output pins LOW.
        for window in self.ppi_loop.windows {
            window.pulse.release();
        }
        for input in self.ppi_loop.inputs {
            input.release();
        }
    }
}

/// The indices of the output and input pins the slots use, in first-seen order. Output pin `outputs[g]` gets
/// window `g`; input pin `inputs[i]` gets input GPIOTE channel `i`.
#[derive(Default)]
struct SlotPins {
    outputs: Vec<u8, MAX_SLOTS, u8>,
    inputs: Vec<u8, MAX_SLOTS, u8>,
}

impl SlotPins {
    fn of(slots: &[Slot]) -> Self {
        let mut pins = Self::default();
        for &Slot {
            pos: KeyPos { row, col },
            ..
        } in slots
        {
            if !pins.outputs.contains(&col) {
                pins.outputs.push(col).ok();
            }
            if !pins.inputs.contains(&row) {
                pins.inputs.push(row).ok();
            }
        }
        pins
    }
}

/// EGU1 event that hands the PPI loop to the next output pin.
const EGU_NEXT_WINDOW: usize = 0;
/// EGU1 event for an input edge in a window where no watched key explains it.
const EGU_UNKNOWN_KEY: usize = 1;

/// The PPI channels the driver owns, one bit each.
struct PpiChannels(u32);

impl PpiChannels {
    /// Link the PPI loop for the slots. Its links stay disabled until [`Sampling::start`]. Fails if they need more
    /// channels than the driver owns. The loop borrows the channels until it is dropped, which disables them, so
    /// a channel is only ever linked while disabled.
    fn link<'a>(
        &'a mut self,
        hardware: &'a Hardware,
        slots: &[Slot],
        pins: &SlotPins,
    ) -> Result<PpiLoop<'a>, WatcherFull> {
        let (rtc, egu) = (pac::RTC2, pac::EGU1);
        let windows = &hardware.windows[..pins.outputs.len()];
        let inputs = &hardware.sense_channels[..pins.inputs.len()];
        let mut ppi_loop = PpiLoop {
            windows,
            inputs,
            always: 0,
            linked: 0,
            _channels: PhantomData,
        };
        let mut window_links = [0; MAX_SLOTS];
        let mut free = self.0;
        // Link the next free channel: `event` triggers `task`, and `fork` through the channel's fork. A link of
        // window `g` joins the PPI group that is enabled only during that window; one without is always enabled.
        let mut link = |event: Reg<u32, RW>, task: Reg<u32, W>, fork: Option<Reg<u32, W>>, window: Option<usize>| {
            if free == 0 {
                return Err(WatcherFull);
            }
            let ch = free.trailing_zeros() as usize;
            free &= free - 1;
            // A channel connects two registers by their fixed addresses.
            let ppi = pac::PPI;
            ppi.ch(ch).eep().write_value(event.as_ptr() as u32);
            ppi.ch(ch).tep().write_value(task.as_ptr() as u32);
            ppi.fork(ch)
                .tep()
                .write_value(fork.map_or(0, |fork| fork.as_ptr() as u32));
            ppi_loop.linked |= 1 << ch;
            match window {
                Some(g) => window_links[g] |= 1 << ch,
                None => ppi_loop.always |= 1 << ch,
            }
            Ok(())
        };

        // Window end: start the next window and restart RTC2. RTC events are synchronised from the 32 kHz
        // domain, so the group chain runs on an EGU event instead.
        let window_end = rtc.events_compare(WindowClock::CC_WINDOW_END);
        link(
            window_end,
            egu.tasks_trigger(EGU_NEXT_WINDOW),
            Some(rtc.tasks_clear()),
            None,
        )?;

        for (g, (window, &col)) in windows.iter().zip(&pins.outputs).enumerate() {
            let pulse_end = rtc.events_compare(WindowClock::CC_PULSE_END);
            let next_window = egu.events_triggered(EGU_NEXT_WINDOW);

            // Pulse end: drive the output pin LOW and COUNT every watched key on it, two tasks per link. An
            // input edge earlier in the window has already cleared a present key's counter, so COUNT leaves it
            // at 1.
            let mut pulse_end_tasks = once(window.pulse.task_clr()).chain(
                (hardware.counters.iter().zip(slots))
                    .filter(|(_, slot)| slot.pos.col == col)
                    .map(|(counter, _)| counter.task_count()),
            );
            while let Some(task) = pulse_end_tasks.next() {
                link(pulse_end, task, pulse_end_tasks.next(), Some(g))?;
            }

            // Next window: hand over to the next output pin. A group's channels don't fire on the event that
            // enables them (hardware assumption H1).
            if windows.len() == 1 {
                link(next_window, window.pulse.task_set(), None, Some(g))?;
            } else {
                let next = &windows[(g + 1) % windows.len()];
                link(
                    next_window,
                    next.pulse.task_set(),
                    Some(next.group.task_enable()),
                    Some(g),
                )?;
                link(next_window, window.group.task_disable(), None, Some(g))?;
            }

            // Input edges: CLEAR the counter of the key that reads pressed at this output and input pin. Any
            // other edge means an unwatched key was pressed or a releasing key bounced, so wake.
            for (input, &row) in inputs.iter().zip(&pins.inputs) {
                let slot = (hardware.counters.iter().zip(slots)).find(|(_, slot)| slot.pos == KeyPos { row, col });
                let task = match slot {
                    Some((counter, slot)) if slot.key.active() => counter.task_clear(),
                    _ => egu.tasks_trigger(EGU_UNKNOWN_KEY),
                };
                link(input.event_in(), task, None, Some(g))?;
            }
        }

        for (window, &links) in windows.iter().zip(&window_links) {
            window.group.set(links);
        }
        Ok(ppi_loop)
    }
}

/// The PPI loop linked for one watch: its windows, input GPIOTE channels and links, one bit per PPI channel.
/// Dropping it disables the links and empties the windows' groups, so the next watch links disabled channels.
struct PpiLoop<'a> {
    windows: &'a [Window],
    inputs: &'a [GpioteChannel],
    /// Links enabled in every window. The others join their window's PPI group.
    always: u32,
    linked: u32,
    _channels: PhantomData<&'a mut PpiChannels>,
}

impl Drop for PpiLoop<'_> {
    fn drop(&mut self) {
        pac::PPI.chenclr().write(|w| w.0 = self.linked);
        for window in self.windows {
            window.group.set(0);
        }
    }
}

/// A watched key's TIMER in low-power counter mode. Its value is 1 after a cycle in which the key was
/// present, and `n + 1` after `n` cycles without it.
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

    fn task_count(&self) -> Reg<u32, W> {
        self.0.tasks_count()
    }

    fn task_clear(&self) -> Reg<u32, W> {
        self.0.tasks_clear()
    }
}

/// The counters of a watch's slots while they count. A started TIMER draws current even in low-power counter
/// mode while nothing counts, and STOP doesn't end that (nRF52 anomaly 78), so dropping this shuts them down.
/// SHUTDOWN keeps the mode and compare values.
#[must_use]
struct Counting<'a> {
    counters: &'a [Counter],
    slots: &'a [Slot],
}

impl<'a> Counting<'a> {
    /// Start counter `i` for slot `i`: a release debounce continues where it left off, a press debounce starts at
    /// "present". Wake on a key that reads pressed at its first absence: a bounce, the start of a release, or
    /// another key masking its input pin. Wake on a key reported pressed at its confirmed release.
    fn start(counters: &'a [Counter], slots: &'a [Slot]) -> Self {
        for (Counter(timer), slot) in counters.iter().zip(slots) {
            let absent = match slot.key {
                WatchedKey::Releasing(left) => DEBOUNCE_MS - left,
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
        Self { counters, slots }
    }

    /// Each slot with its counter.
    fn slots(&self) -> impl Iterator<Item = (Started<'_>, &Slot)> {
        self.counters.iter().map(Started).zip(self.slots)
    }

    /// A wake armed in [`Counting::start`] fired.
    fn woke(&self) -> bool {
        self.slots().any(|(counter, slot)| {
            (slot.key.active() && counter.hit_first_absence())
                || (slot.key.pressed() && counter.hit_confirmed_absence())
        })
    }
}

impl Drop for Counting<'_> {
    fn drop(&mut self) {
        for (Counter(timer), _) in self.counters.iter().zip(self.slots) {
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
struct Started<'a>(&'a Counter);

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

    /// The key missed `DEBOUNCE_MS` cycles in a row: its release is confirmed.
    fn hit_confirmed_absence(self) -> bool {
        self.0.0.events_compare(Counter::CC_CONFIRMED_ABSENCE).read() != 0
    }
}

/// RTC2, which times the windows of the PPI loop. It runs only during a watch: a CPU access to a running RTC can
/// fire a COMPARE event twice (nRF52840 anomaly 179), which would COUNT a present key as absent. So only a
/// [`StoppedClock`] writes RTC2, and a [`RunningClock`] can only stop it.
struct WindowClock(Peri<'static, peripherals::RTC2>);

impl WindowClock {
    /// RTC2 ticks per ~1 ms cycle at 32.768 kHz: 32 ticks of 30.5 µs.
    const CYCLE_TICKS: u32 = 32_768 / 1000;
    /// Compare channel that ends the pulse, one tick into the window.
    const CC_PULSE_END: usize = 0;
    /// Compare channel that ends the window.
    const CC_WINDOW_END: usize = 1;
    /// RTC2 tasks take effect up to ~46 µs late. Two ticks cover it.
    const TASK_DELAY: Duration = Duration::from_micros(62);

    fn new(rtc: Peri<'static, peripherals::RTC2>) -> Self {
        let regs = pac::RTC2;
        regs.prescaler().write(|w| w.set_prescaler(0));
        regs.cc(Self::CC_PULSE_END).write(|w| w.set_compare(1));
        // RTC events reach PPI only when routed.
        regs.evtenset().write(|w| {
            w.set_compare(Self::CC_PULSE_END, true);
            w.set_compare(Self::CC_WINDOW_END, true);
        });
        Self(rtc)
    }

    /// Wait until RTC2 has stopped: the last watch's STOP may not have landed yet.
    async fn stopped(&mut self) -> StoppedClock<'_> {
        Timer::after(Self::TASK_DELAY).await;
        StoppedClock(PhantomData)
    }
}

/// RTC2 while it is stopped, so the CPU may write it.
struct StoppedClock<'a>(PhantomData<&'a mut WindowClock>);

impl<'a> StoppedClock<'a> {
    /// Start cycles of `windows` windows from 0.
    fn start(self, windows: usize) -> RunningClock<'a> {
        // A PPI-triggered RTC CLEAR lands one tick late, so a window of `CC + 1` ticks keeps the cycle at
        // about `CYCLE_TICKS` (30 ticks for 3 windows).
        let window_ticks = WindowClock::CYCLE_TICKS / windows as u32;
        let rtc = pac::RTC2;
        rtc.cc(WindowClock::CC_WINDOW_END)
            .write(|w| w.set_compare(window_ticks - 1));
        rtc.tasks_clear().write_value(1);
        rtc.tasks_start().write_value(1);
        RunningClock(PhantomData)
    }
}

/// RTC2 while it runs. Dropping it stops RTC2, the one write a running RTC needs.
#[must_use]
struct RunningClock<'a>(PhantomData<&'a mut WindowClock>);

impl Drop for RunningClock<'_> {
    fn drop(&mut self) {
        pac::RTC2.tasks_stop().write_value(1);
    }
}

/// A GPIOTE channel the driver owns.
struct GpioteChannel(u8);

impl GpioteChannel {
    /// Hand output pin `pin` to the channel, starting LOW, so PPI can pulse it with SET and CLR.
    fn pulse(&self, pin: &PpiOutputPin) {
        pac::GPIOTE.config(self.0 as usize).write(|w| {
            w.set_mode(GpioteMode::Task);
            w.set_psel(pin.id % 32);
            w.set_port(pin.id >= 32);
            w.set_polarity(Polarity::None);
            w.set_outinit(Outinit::Low);
        });
    }

    /// Hand input pin `pin` to the channel, which raises its IN event on a rising edge.
    fn sense(&self, pin: &PpiInputPin) {
        pac::GPIOTE.config(self.0 as usize).write(|w| {
            w.set_mode(GpioteMode::Event);
            w.set_psel(pin.id % 32);
            w.set_port(pin.id >= 32);
            w.set_polarity(Polarity::LoToHi);
        });
    }

    /// Give the pin back to GPIO.
    fn release(&self) {
        pac::GPIOTE
            .config(self.0 as usize)
            .write(|w| w.set_mode(GpioteMode::Disabled));
    }

    fn task_set(&self) -> Reg<u32, W> {
        pac::GPIOTE.tasks_set(self.0 as usize)
    }

    fn task_clr(&self) -> Reg<u32, W> {
        pac::GPIOTE.tasks_clr(self.0 as usize)
    }

    fn event_in(&self) -> Reg<u32, RW> {
        pac::GPIOTE.events_in(self.0 as usize)
    }
}

/// A PPI group the driver owns.
struct PpiGroup(u8);

impl PpiGroup {
    /// Make `channels` the group's channels, one bit each.
    fn set(&self, channels: u32) {
        pac::PPI.chg(self.0 as usize).write(|w| w.0 = channels);
    }

    fn task_enable(&self) -> Reg<u32, W> {
        pac::PPI.tasks_chg(self.0 as usize).en()
    }

    fn task_disable(&self) -> Reg<u32, W> {
        pac::PPI.tasks_chg(self.0 as usize).dis()
    }
}

/// A window's GPIOTE channel, which pulses its output pin, and PPI group, which enables its links.
struct Window {
    pulse: GpioteChannel,
    group: PpiGroup,
}

/// A TIMER that can count a watched key: [`counter_timers!`] lists them and gives each a
/// [`PpiInterruptHandler`].
trait CounterTimer: timer::Instance {
    const REGS: pac::timer::Timer;
}

/// Turns an owned TIMER into a counter, with its interrupt enabled. `I` must bind the TIMER's interrupt.
struct IntoCounter<I>(PhantomData<I>);

impl<T, I> Func<Peri<'static, T>> for IntoCounter<I>
where
    T: CounterTimer,
    PpiInterruptHandler: Handler<T::Interrupt>,
    I: Binding<T::Interrupt, PpiInterruptHandler>,
{
    type Output = Counter;

    fn call(_timer: Peri<'static, T>) -> Counter {
        const {
            core::assert!(
                Counter::CONFIRMED_ABSENCE_COUNT > Counter::FIRST_ABSENCE_COUNT,
                "the PPI matrix needs a debounce time of at least 2 ms"
            )
        };
        let timer = T::REGS;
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
        T::Interrupt::set_priority(PRIORITY);
        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };
        Counter(timer)
    }
}

struct IntoGpioteChannel;

impl<T: gpiote::Channel> Func<Peri<'static, T>> for IntoGpioteChannel {
    type Output = GpioteChannel;

    fn call(ch: Peri<'static, T>) -> GpioteChannel {
        GpioteChannel(ch.number() as u8)
    }
}

struct IntoWindow;

impl<G: gpiote::Channel, P: ppi::Group> Func<(Peri<'static, G>, Peri<'static, P>)> for IntoWindow {
    type Output = Window;

    fn call((pulse, group): (Peri<'static, G>, Peri<'static, P>)) -> Window {
        Window {
            pulse: IntoGpioteChannel::call(pulse),
            group: PpiGroup(group.number() as u8),
        }
    }
}

/// Turns an owned PPI channel into its bit in [`PpiChannels`]. Only configurable channels can be linked.
struct PpiChannelBit;

impl<T: ppi::ConfigurableChannel> Func<Peri<'static, T>> for PpiChannelBit {
    type Output = u32;

    fn call(ch: Peri<'static, T>) -> u32 {
        1 << ch.number()
    }
}

/// Collect the handles a list of owned peripherals maps to. The list must fill the array exactly, so the driver
/// owns one peripheral per handle it uses.
fn collect<L, T, const N: usize>(list: L) -> [T; N]
where
    L: HList + HFoldLeftable<fn(Vec<T, N>, T) -> Vec<T, N>, Vec<T, N>, Output = Vec<T, N>>,
{
    const { core::assert!(L::LEN == N, "the driver must own one peripheral per handle") };
    let handles = list.foldl(
        |mut handles, handle| {
            handles.push(handle).ok();
            handles
        },
        Vec::new(),
    );
    let Ok(handles) = handles.into_array() else {
        unreachable!()
    };
    handles
}

static WAKER: AtomicWaker = AtomicWaker::new();

/// Wakes the driver. Bind it to TIMER1–4 and EGU1_SWI1.
pub struct PpiInterruptHandler;

macro_rules! wake_on {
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

macro_rules! counter_timers {
    ($($timer:ident),*) => {
        $(impl CounterTimer for peripherals::$timer {
            const REGS: pac::timer::Timer = pac::$timer;
        })*
        wake_on!($($timer => $timer),*);
    };
}

counter_timers!(TIMER1, TIMER2, TIMER3, TIMER4);
wake_on!(EGU1_SWI1 => EGU1);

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
}

/// The TIMERs that count the watched keys, one per slot.
pub type CounterTimers = (
    Peri<'static, peripherals::TIMER1>,
    Peri<'static, peripherals::TIMER2>,
    Peri<'static, peripherals::TIMER3>,
    Peri<'static, peripherals::TIMER4>,
);

/// Peripherals the driver drives through their registers. Owning them keeps other drivers off them.
// Embassy has no type-erased PPI or GPIOTE channel, so each one is its own type.
#[allow(clippy::type_complexity)]
pub struct PpiPeripherals {
    pub rtc: Peri<'static, peripherals::RTC2>,
    pub egu: Peri<'static, peripherals::EGU1>,
    pub timers: CounterTimers,
    /// One GPIOTE channel per window, which pulses its output pin.
    pub pulse_channels: (
        Peri<'static, peripherals::GPIOTE_CH0>,
        Peri<'static, peripherals::GPIOTE_CH1>,
        Peri<'static, peripherals::GPIOTE_CH2>,
        Peri<'static, peripherals::GPIOTE_CH3>,
    ),
    /// One PPI group per window, which enables the window's links.
    pub ppi_groups: (
        Peri<'static, peripherals::PPI_GROUP0>,
        Peri<'static, peripherals::PPI_GROUP1>,
        Peri<'static, peripherals::PPI_GROUP2>,
        Peri<'static, peripherals::PPI_GROUP3>,
    ),
    /// One GPIOTE channel per watched input pin.
    pub sense_channels: (
        Peri<'static, peripherals::GPIOTE_CH4>,
        Peri<'static, peripherals::GPIOTE_CH5>,
        Peri<'static, peripherals::GPIOTE_CH6>,
        Peri<'static, peripherals::GPIOTE_CH7>,
    ),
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
}
