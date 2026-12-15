//! nRF52840 [`WatchedMatrixDriver`] for col2row matrices that samples a held key with PPI, so the CPU sleeps while
//! one key is held. Two or more keys are polled.
//!
//! Terms used throughout:
//! - **Output pin**: a column, driven HIGH to scan it. **Input pin**: a row, with a pull-down.
//! - **Cycle**: `matrix_scan_interval_us`, one sample of the watched key. It ends with a **pulse** on the key's
//!   output pin.
//! - The key is **present** in a cycle if its input pin rises during the pulse.
//!
//! The watched key clocks RTC2 itself. A compare starts the pulse, and the key's input edge ends the pulse and
//! restarts RTC2. While the key is absent the pulse stays on and RTC2 runs on, so RTC2 counts the time since the
//! key was last present, and its compares wake the CPU on the first absence and on a confirmed release.
//!
//! The driver owns RTC2, two GPIOTE channels and two PPI channels. A CPU access to a running RTC can fire a COMPARE
//! event twice (nRF52840 anomaly 179), so the CPU sets RTC2 up only while it is stopped, and while a [`Sampling`]
//! runs it touches RTC2 only from the interrupt and once the PPI links are off.

use core::future::{pending, poll_fn};
use core::sync::atomic::{AtomicBool, Ordering, compiler_fence};
use core::task::Poll;

use embassy_futures::select::{select_array, select3};
use embassy_nrf::gpio::{Input, InterruptHandler as GpioInterruptHandler, Level, Output, OutputDrive, Pin, Pull};
use embassy_nrf::gpiote::{self, GpiotePin};
use embassy_nrf::interrupt::typelevel::{self, Binding, Handler};
use embassy_nrf::interrupt::{Interrupt, InterruptExt, Priority};
use embassy_nrf::mode::Async;
use embassy_nrf::pac::common::{RW, Reg, W};
use embassy_nrf::pac::gpiote::vals::{Mode as GpioteMode, Outinit, Polarity};
use embassy_nrf::ppi::ConfigurableChannel;
use embassy_nrf::{Peri, pac, peripherals};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};
use futures::future::Either;
use rmk_types::key_position::KeyPos;

use super::{DEBOUNCE_MS, KeyStates, WatchedKey, WatchedMatrixDriver, WatcherFull};
use crate::{DEBOUNCE_THRESHOLD, MATRIX_SCAN_INTERVAL_US};

/// MPSL owns interrupt priorities 0 and 1.
const PRIORITY: Priority = Priority::P3;

/// The scan interval in RTC2 ticks of 30.5 µs (32.768 kHz), rounded down.
const INTERVAL_TICKS: u32 = (MATRIX_SCAN_INTERVAL_US as u64 * 32_768 / 1_000_000) as u32;
/// The CPU writes the compares at a count of 0, and a compare written as the count or the count + 1 may not fire.
const MIN_CYCLE_TICKS: u32 = 4;
/// RTC2 ticks per cycle. Every nRF52840 build with `async_matrix` compiles the driver, so a shorter interval is
/// raised to the minimum here and rejected only in [`PpiMatrixDriver::new`].
const CYCLE_TICKS: u32 = if INTERVAL_TICKS < MIN_CYCLE_TICKS {
    MIN_CYCLE_TICKS
} else {
    INTERVAL_TICKS
};
/// Compare that starts the pulse: the cycle, as a PPI-triggered CLEAR lands one tick late.
const CC_PULSE_START: usize = 0;
const PULSE_START: u32 = CYCLE_TICKS - 1;
/// Compare that fires once the key missed its pulse. The edge's CLEAR lands one tick after the pulse start at the
/// latest, so the count of a present key never reaches it.
const CC_FIRST_ABSENCE: usize = 1;
const FIRST_ABSENCE: u32 = PULSE_START + 2;
/// Compare that fires once the key has been absent for the rest of its release debounce. It only wakes the CPU,
/// which reads the count: if the key bounced since the watch started, the debounce restarted and isn't over yet.
const CC_CONFIRMED_ABSENCE: usize = 2;
/// The release debounce, rounded up.
const DEBOUNCE_TICKS: u32 = (DEBOUNCE_MS as u32 * 32_768).div_ceil(1000);
/// RTC2 STOP, CLEAR and START take effect up to ~46 µs late, so wait 62 µs at 64 MHz after the STOP.
const TASK_DELAY_CYCLES: u32 = 62 * 64;

pub struct PpiMatrixDriver<const ROW: usize, const COL: usize> {
    rows: [PpiInputPin; ROW],
    cols: [PpiOutputPin; COL],
    /// Drives the watched key's output pin.
    pulse: GpioteChannel,
    /// Senses the watched key's input pin.
    sense: GpioteChannel,
    /// The two PPI channels. Their links never change, so they're linked once and only enabled during a watch.
    links: u32,
}

impl<const ROW: usize, const COL: usize> PpiMatrixDriver<ROW, COL> {
    /// The channels are consumed for good: without them nobody else can drive the same hardware, and the driver
    /// keeps only their numbers.
    pub fn new<I: Binding<typelevel::RTC2, PpiInterruptHandler>>(
        rows: [PpiInputPin; ROW],
        cols: [PpiOutputPin; COL],
        _rtc: Peri<'static, peripherals::RTC2>,
        ppi_channels: (
            Peri<'static, impl ConfigurableChannel>,
            Peri<'static, impl ConfigurableChannel>,
        ),
        gpiote_channels: (Peri<'static, impl gpiote::Channel>, Peri<'static, impl gpiote::Channel>),
        _irq: I,
    ) -> Self {
        const {
            core::assert!(
                INTERVAL_TICKS >= MIN_CYCLE_TICKS,
                "the PPI matrix needs a matrix_scan_interval_us of at least 123 (4 RTC ticks)"
            );
            // With no debounce, the confirmed-absence compare would fire on every pulse.
            core::assert!(
                DEBOUNCE_THRESHOLD >= 1,
                "the PPI matrix needs a debounce time of at least 1 ms"
            );
        }
        let pulse = GpioteChannel(gpiote_channels.0.number());
        let sense = GpioteChannel(gpiote_channels.1.number());
        let (start, edge) = (ppi_channels.0.number(), ppi_channels.1.number());
        let rtc = pac::RTC2;
        rtc.prescaler().write(|w| w.set_prescaler(0));
        rtc.evtenset().write(|w| {
            for cc in [CC_PULSE_START, CC_FIRST_ABSENCE, CC_CONFIRMED_ABSENCE] {
                w.set_compare(cc, true);
            }
        });
        connect(start, rtc.events_compare(CC_PULSE_START), pulse.task_set(), None);
        connect(edge, sense.event_in(), pulse.task_clr(), Some(rtc.tasks_clear()));
        Interrupt::RTC2.set_priority(PRIORITY);
        Interrupt::RTC2.unpend();
        unsafe { Interrupt::RTC2.enable() };
        Self {
            rows,
            cols,
            pulse,
            sense,
            links: 1 << start | 1 << edge,
        }
    }
}

impl<const ROW: usize, const COL: usize> WatchedMatrixDriver<ROW, COL> for PpiMatrixDriver<ROW, COL> {
    fn scan(&mut self) -> [[bool; ROW]; COL] {
        // A watch leaves the output pins of unwatched keys HIGH.
        for col_pin in &mut self.cols {
            col_pin.pin.set_low();
        }
        let mut active = [[false; ROW]; COL];
        for (col_pin, active) in self.cols.iter_mut().zip(&mut active) {
            // Let the input pins discharge through the pull-downs (< 1 µs) from the previous output pin.
            cortex_m::asm::delay(64);
            // Reading a GPIO takes longer than an input pin needs to rise.
            col_pin.pin.set_high();
            for (row_pin, active) in self.rows.iter().zip(active) {
                *active = row_pin.pin.is_high();
            }
            col_pin.pin.set_low();
        }
        active
    }

    async fn watch(&mut self, keys: &mut KeyStates<ROW, COL>) -> Result<(), WatcherFull> {
        let watched = {
            let mut needing_watch = keys.needing_watch();
            let first = needing_watch.next();
            if needing_watch.next().is_some() {
                return Err(WatcherFull);
            }
            first
        };
        // Output pins of unwatched keys go HIGH, so a press on one raises its input pin.
        for (col, col_pin) in self.cols.iter_mut().enumerate() {
            if watched.is_none_or(|(pos, _)| pos.col as usize != col) {
                col_pin.pin.set_high();
            }
        }
        let Some((pos, key)) = watched else {
            wait_for_unwatched_high(&mut self.rows, None).await;
            return Ok(());
        };

        let sampling = Sampling::start(self, pos, key);
        let slept_at = Instant::now();
        // The hardware sees bounces but can't time a steady press, so wake when the press debounce ends.
        let press_debounce_end = match key {
            WatchedKey::Pressing(left) => Some(slept_at + Duration::from_millis(left.into())),
            WatchedKey::Held | WatchedKey::Releasing(_) => None,
        };
        let (woke_at, count) = sampling.sleep(press_debounce_end).await;

        // Read the sample back. The PPI loop gave the pins back to GPIO: the watched output pin is LOW again, the
        // unwatched ones still HIGH, so an input pin that reads high is held by an unwatched key, which hides the
        // watched key's edges. Let the input pin discharge from the watched output pin first, as in `scan`.
        cortex_m::asm::delay(64);
        let masked = self.rows[pos.row as usize].pin.is_high();
        // Whether the key was present at all during the watch.
        let seen = self.sense.event_in().read() != 0;
        let hit_first_absence = pac::RTC2.events_compare(CC_FIRST_ABSENCE).read() != 0;
        // RTC2 counts from the watch start until the key was seen, and from its last pulse after.
        let absent_ticks = absent_before(key, seen) + count.saturating_sub(PULSE_START);
        // Only the sleep counts, not the setup before it, so a press debounce never ends early.
        let slept = (woke_at - slept_at).as_millis().min(DEBOUNCE_MS.into()) as u8;
        let time_left = match key {
            // A masked key may be present, so it keeps its reported state, and the scan right after decides.
            WatchedKey::Held | WatchedKey::Releasing(_) if masked => None,
            // Whole milliseconds, rounded down, so a release debounce never ends early. The CPU wakes on a
            // confirmed release, so the count stays small.
            WatchedKey::Held | WatchedKey::Releasing(_) => (absent_ticks > 0).then(|| {
                let absent_ms = (absent_ticks as u64 * 1000 / 32_768) as u32;
                (DEBOUNCE_MS as u32).saturating_sub(absent_ms) as u8
            }),
            // A missed edge is a bounce, which restarts the press debounce, unless the input pin is masked.
            WatchedKey::Pressing(_) if hit_first_absence && !masked => Some(DEBOUNCE_MS),
            WatchedKey::Pressing(left) => Some(left.saturating_sub(slept)),
        };
        keys.set_time_left(pos, time_left);
        Ok(())
    }
}

/// Sleep until an input pin other than `watched` goes HIGH. The watched input pin pulses every cycle, so it would
/// end the wait at once. `each_mut` hands out the pins in row order.
async fn wait_for_unwatched_high<const ROW: usize>(rows: &mut [PpiInputPin; ROW], watched: Option<u8>) {
    let mut row = 0;
    select_array(rows.each_mut().map(|row_pin| {
        let is_watched = watched == Some(row);
        row += 1;
        if is_watched {
            Either::Left(pending())
        } else {
            Either::Right(row_pin.pin.wait_for_high())
        }
    }))
    .await;
}

/// The ticks `key` was absent before the watch, rounded down, unless it was `seen` during the watch.
fn absent_before(key: WatchedKey, seen: bool) -> u32 {
    match key {
        WatchedKey::Releasing(left) if !seen => (DEBOUNCE_MS - left) as u32 * 32_768 / 1000,
        WatchedKey::Releasing(_) | WatchedKey::Held | WatchedKey::Pressing(_) => 0,
    }
}

/// The PPI loop sampling the watched key while the CPU sleeps. It holds the driver, so nothing else drives the pins
/// while GPIOTE controls them or writes RTC2 while it runs. Dropping it stops the loop and RTC2 and gives the pins
/// back to GPIO.
#[must_use]
struct Sampling<'d, const ROW: usize, const COL: usize> {
    driver: &'d mut PpiMatrixDriver<ROW, COL>,
    row: u8,
}

impl<'d, const ROW: usize, const COL: usize> Sampling<'d, ROW, COL> {
    /// Hand the key's pins to GPIOTE and start RTC2 as its counter, waking on the compares that matter for it.
    fn start(driver: &'d mut PpiMatrixDriver<ROW, COL>, pos: KeyPos, key: WatchedKey) -> Self {
        // Let the STOP of the last watch take effect, so RTC2 is stopped at a count of 0 before the CPU writes it.
        cortex_m::asm::delay(TASK_DELAY_CYCLES);
        driver.pulse.drive(&driver.cols[pos.col as usize]);
        driver.sense.sense(&driver.rows[pos.row as usize]);
        driver.sense.event_in().write_value(0);
        let rtc = pac::RTC2;
        // The release debounce, less what `absent_before` counts from before the watch, so the count reads a whole
        // debounce at the wake.
        let confirmed = PULSE_START + DEBOUNCE_TICKS - absent_before(key, false);
        rtc.cc(CC_PULSE_START).write(|w| w.set_compare(PULSE_START));
        rtc.cc(CC_FIRST_ABSENCE).write(|w| w.set_compare(FIRST_ABSENCE));
        rtc.cc(CC_CONFIRMED_ABSENCE).write(|w| w.set_compare(confirmed));
        for cc in [CC_FIRST_ABSENCE, CC_CONFIRMED_ABSENCE] {
            rtc.events_compare(cc).write_value(0);
        }
        WOKE.store(false, Ordering::Relaxed);
        // Keep the store before the interrupt can fire: the register writes below are volatile, which doesn't
        // order them against it.
        compiler_fence(Ordering::SeqCst);
        rtc.intenset().write(|w| {
            w.set_compare(CC_FIRST_ABSENCE, key.active());
            w.set_compare(CC_CONFIRMED_ABSENCE, key.pressed());
        });
        // The first pulse comes at the end of the cycle, about a cycle after the CPU's scan.
        rtc.tasks_start().write_value(1);
        pac::PPI.chenset().write(|w| w.0 = driver.links);
        Self { driver, row: pos.row }
    }

    /// Sleep until the watched key may have changed, another key is pressed or `deadline` passes. Return when it
    /// woke and RTC2's count then.
    async fn sleep(self, deadline: Option<Instant>) -> (Instant, u32) {
        let interrupt = poll_fn(|cx| {
            WAKER.register(cx.waker());
            if WOKE.load(Ordering::Relaxed) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        // A press of an unwatched key raises its input pin, as its output pin is HIGH.
        let unwatched_press = wait_for_unwatched_high(&mut self.driver.rows, Some(self.row));
        let deadline = match deadline {
            Some(at) => Either::Left(Timer::at(at)),
            None => Either::Right(pending()),
        };
        select3(interrupt, unwatched_press, deadline).await;
        let woke_at = Instant::now();
        // Stop the loop before reading the count, so no edge clears it and a doubled COMPARE event (anomaly 179)
        // can't start a pulse.
        pac::PPI.chenclr().write(|w| w.0 = self.driver.links);
        (woke_at, pac::RTC2.counter().read().counter())
    }
}

impl<const ROW: usize, const COL: usize> Drop for Sampling<'_, ROW, COL> {
    fn drop(&mut self) {
        // Disabling the links stops the loop at once.
        pac::PPI.chenclr().write(|w| w.0 = self.driver.links);
        // Clear RTC2 with the stop, so the next watch writes its compares at a count of 0.
        let rtc = pac::RTC2;
        rtc.tasks_stop().write_value(1);
        rtc.tasks_clear().write_value(1);
        rtc.intenclr().write(|w| {
            w.set_compare(CC_FIRST_ABSENCE, true);
            w.set_compare(CC_CONFIRMED_ABSENCE, true);
        });
        // Released GPIOTE channels give their pins back to GPIO, which drives the watched output pin LOW.
        self.driver.pulse.release();
        self.driver.sense.release();
    }
}

/// Connect PPI channel `ch`: `event` triggers `task`, and `fork` through the channel's fork. A channel connects two
/// registers by their fixed addresses.
fn connect(ch: usize, event: Reg<u32, RW>, task: Reg<u32, W>, fork: Option<Reg<u32, W>>) {
    let ppi = pac::PPI;
    ppi.ch(ch).eep().write_value(event.as_ptr() as u32);
    ppi.ch(ch).tep().write_value(task.as_ptr() as u32);
    ppi.fork(ch)
        .tep()
        .write_value(fork.map_or(0, |fork| fork.as_ptr() as u32));
}

#[derive(Clone, Copy)]
struct GpioteChannel(usize);

impl GpioteChannel {
    /// Drive `pin` from this channel's tasks, starting LOW.
    fn drive(self, pin: &PpiOutputPin) {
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

    fn release(self) {
        pac::GPIOTE.config(self.0).write(|w| w.set_mode(GpioteMode::Disabled));
    }

    fn task_set(self) -> Reg<u32, W> {
        pac::GPIOTE.tasks_set(self.0)
    }

    fn task_clr(self) -> Reg<u32, W> {
        pac::GPIOTE.tasks_clr(self.0)
    }

    fn event_in(self) -> Reg<u32, RW> {
        pac::GPIOTE.events_in(self.0)
    }
}

static WAKER: AtomicWaker = AtomicWaker::new();
/// Set by the RTC2 interrupt, so the task doesn't read the running RTC to find out why it woke.
static WOKE: AtomicBool = AtomicBool::new(false);

/// Wakes the matrix from RTC2. Only the compares the watched key needs enable the interrupt, so any interrupt is a
/// wake. The handler disables it and wakes the task; the events stay set for the task to read.
pub struct PpiInterruptHandler;

impl Handler<typelevel::RTC2> for PpiInterruptHandler {
    unsafe fn on_interrupt() {
        let rtc = pac::RTC2;
        rtc.intenclr().write(|w| w.0 = u32::MAX);
        // Let the write land before returning, so the interrupt doesn't fire again.
        rtc.intenclr().read();
        WOKE.store(true, Ordering::Relaxed);
        WAKER.wake();
    }
}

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
