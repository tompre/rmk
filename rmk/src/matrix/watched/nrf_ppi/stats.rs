//! Measurements for checking the PPI driver on hardware. None of this is needed for watching: the
//! driver calls these hooks and logs a summary every `STATS_INTERVAL`.

use embassy_nrf::pac;
use embassy_time::{Duration, Instant};

use super::{COUNTERS, EGU_UNKNOWN_KEY, MAX_SLOTS, RTC_CC_WINDOW_END, Slot};

/// The driver logs its stats at the first wake after this much time.
const STATS_INTERVAL: Duration = Duration::from_secs(10);

/// What ended a `PpiKeyWatcher::watch`.
#[derive(Clone, Copy)]
pub(super) enum Wake {
    /// A press on an unwatched input pin.
    Port,
    /// A press deadline passed.
    Deadline,
    /// A counter compare or the EGU unknown-key event.
    Interrupt,
}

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
    /// Interrupt wakes without a counter or EGU event to explain them.
    spurious_wakes: u32,
    /// Starts that had to wait for RTC2 to settle.
    restart_waits: u32,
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

    pub(super) fn record_restart(&mut self, waited: bool) {
        self.counts.restart_waits += u32::from(waited);
    }

    /// Run before stopping RTC2. A counter past CC1 means the PPI loop stalled until the 24-bit wrap.
    pub(super) fn check_rtc(&mut self) {
        let rtc = pac::RTC2;
        if rtc.counter().read().counter() > rtc.cc(RTC_CC_WINDOW_END).read().compare() + 1 {
            self.counts.rtc_overruns += 1;
            warn!("ppi: RTC2 counter ran past CC1");
        }
    }

    /// Account a `watch` that started at `slept_at`. Run before reading the counters back.
    pub(super) fn record_sleep(&mut self, slept_at: Instant, wake: Wake, slots: &[Slot], output_pins: usize) {
        let counts = &mut self.counts;
        counts.watching[output_pins - 1] += Instant::now() - slept_at;
        match wake {
            Wake::Port => counts.port_wakes += 1,
            Wake::Deadline => counts.deadline_wakes += 1,
            Wake::Interrupt => {
                let mut counters = COUNTERS.iter().zip(slots);
                if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 {
                    counts.unknown_key_wakes += 1;
                } else if counters
                    .clone()
                    .any(|(counter, slot)| slot.key.pressed() && counter.hit_confirmed_absence())
                {
                    counts.release_wakes += 1;
                } else if counters.any(|(counter, slot)| slot.key.active() && counter.hit_first_absence()) {
                    // Only keys that read pressed have the first absence armed.
                    counts.first_absence_wakes += 1;
                } else {
                    counts.spurious_wakes += 1;
                }
            }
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
            "ppi wakes: port {}, deadline {}, first absence {}, release {}, unknown key {}, spurious {}, restart waits {}, press restarts {}, rtc overruns {}",
            c.port_wakes,
            c.deadline_wakes,
            c.first_absence_wakes,
            c.release_wakes,
            c.unknown_key_wakes,
            c.spurious_wakes,
            c.restart_waits,
            c.press_restarts,
            c.rtc_overruns
        );
        self.since = now;
        self.counts = Counts::default();
    }
}
