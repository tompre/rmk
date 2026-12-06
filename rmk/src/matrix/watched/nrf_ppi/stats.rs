//! Measurements for checking the PPI driver on hardware, enabled by the `ppi_stats` feature. None of
//! this is needed for watching: the driver calls these hooks and logs a summary every `STATS_INTERVAL`.

use embassy_nrf::pac;
use embassy_time::{Duration, Instant};

use super::{COUNTERS, EGU_UNKNOWN_KEY, MAX_SLOTS, Slot, WindowClock};

/// The driver logs its stats at the first wake after this much time.
const STATS_INTERVAL: Duration = Duration::from_secs(10);

/// Counters for checking the driver on hardware, logged and reset every `STATS_INTERVAL`.
#[derive(Default)]
struct Counts {
    /// Time watching with 1–4 output pins.
    watching: [Duration; MAX_SLOTS],
    port_wakes: u32,
    deadline_wakes: u32,
    first_absence_wakes: u32,
    release_wakes: u32,
    unknown_key_wakes: u32,
    /// Press debounces restarted by a missed edge.
    press_restarts: u32,
    /// Times the RTC2 counter ran past CC1, which stalls the PPI loop.
    rtc_overruns: u32,
}

pub(super) struct Stats {
    since: Instant,
    counts: Counts,
}

impl Stats {
    pub(super) fn new() -> Self {
        Self {
            since: Instant::now(),
            counts: Counts::default(),
        }
    }

    pub(super) fn record_press_restart(&mut self) {
        self.counts.press_restarts += 1;
    }

    /// Run before starting the clock: counts the starts that have to wait for its last STOP to settle.
    /// Run before stopping the loop. A counter past CC1 means the PPI loop stalled until the 24-bit wrap.
    pub(super) fn check_rtc(&mut self) {
        let rtc = pac::RTC2;
        if rtc.counter().read().counter() > rtc.cc(WindowClock::CC_WINDOW_END).read().compare() + 1 {
            self.counts.rtc_overruns += 1;
            warn!("ppi: RTC2 counter ran past CC1");
        }
    }

    /// Account a sleep that started at `slept_at` and woke on a counter or the EGU, the press `deadline`, or
    /// else a press on an unwatched input pin. Run right after waking.
    pub(super) fn record_sleep(
        &mut self,
        slept_at: Instant,
        deadline: Option<Instant>,
        slots: &[Slot],
        output_pins: usize,
    ) {
        let counts = &mut self.counts;
        let now = Instant::now();
        counts.watching[output_pins - 1] += now - slept_at;
        let mut counters = COUNTERS.iter().zip(slots);
        if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 {
            counts.unknown_key_wakes += 1;
        } else if (counters.clone()).any(|(counter, slot)| slot.key.pressed() && counter.hit_confirmed_absence()) {
            counts.release_wakes += 1;
        } else if counters.any(|(counter, slot)| slot.key.active() && counter.hit_first_absence()) {
            // Only keys that read pressed have the first absence armed.
            counts.first_absence_wakes += 1;
        } else if deadline.is_some_and(|at| at <= now) {
            counts.deadline_wakes += 1;
        } else {
            counts.port_wakes += 1;
        }
    }

    pub(super) fn log_if_due(&mut self) {
        let now = Instant::now();
        if now < self.since + STATS_INTERVAL {
            return;
        }
        let c = &self.counts;
        info!(
            "ppi stats over {} ms: watching ms with [1, 2, 3, 4] output pins {:?}",
            (now - self.since).as_millis(),
            c.watching.map(|d| d.as_millis())
        );
        info!(
            "ppi wakes: port {}, deadline {}, first absence {}, release {}, unknown key {}, press restarts {}, rtc overruns {}",
            c.port_wakes,
            c.deadline_wakes,
            c.first_absence_wakes,
            c.release_wakes,
            c.unknown_key_wakes,
            c.press_restarts,
            c.rtc_overruns
        );
        self.since = now;
        self.counts = Counts::default();
    }
}
