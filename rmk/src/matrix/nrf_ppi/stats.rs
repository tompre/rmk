//! Measurements for checking the PPI matrix on hardware. None of this is needed for scanning: the
//! matrix calls these hooks and logs a summary every `STATS_INTERVAL`.

use embassy_nrf::pac;
use embassy_time::{Duration, Instant};

use super::{COUNTERS, EGU_UNKNOWN_KEY, Grid, MAX_WATCHED, RTC_CC_WINDOW_END, Watches};

/// The matrix logs its stats at the first wake after this much time.
const STATS_INTERVAL: Duration = Duration::from_secs(10);
/// Stats buckets: idle, 1–4 output pins, and polling.
const STATS_BUCKETS: usize = MAX_WATCHED + 2;

/// What ended a sleep.
#[derive(Clone, Copy)]
pub(super) enum Wake {
    /// A key press while nothing was watched.
    Idle,
    /// The next polling sample is due.
    Poll,
    /// A press on an unwatched input pin.
    Port,
    /// A press deadline passed.
    Deadline,
    /// A counter compare or the EGU unknown-key event.
    Interrupt,
}

/// Counters for checking the matrix on hardware, logged and reset every `STATS_INTERVAL`.
#[derive(Default)]
struct Counts {
    awake: Duration,
    /// Time asleep while idle, with 1–4 output pins in hardware, and while polling.
    asleep: [Duration; STATS_BUCKETS],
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
    /// Debouncing presses that read released before their deadline.
    short_taps: u32,
    polling_entries: u32,
    /// Times the RTC2 counter ran past CC1, which stalls the PPI loop.
    rtc_overruns: u32,
}

pub(super) struct Stats {
    since: Instant,
    /// End of the last sleep, where the matrix started running on the CPU.
    woke_at: Instant,
    /// Whether the last sleep was a polling one.
    polling: bool,
    counts: Counts,
}

impl Stats {
    pub(super) fn new() -> Self {
        let now = Instant::now();
        Self {
            since: now,
            woke_at: now,
            polling: false,
            counts: Counts::default(),
        }
    }

    pub(super) fn record_report(&mut self, pressed: bool) {
        if pressed {
            self.counts.presses += 1;
        } else {
            self.counts.releases += 1;
        }
    }

    pub(super) fn record_press_restart(&mut self) {
        self.counts.press_restarts += 1;
    }

    pub(super) fn record_short_tap(&mut self) {
        self.counts.short_taps += 1;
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

    /// Account a sleep that started at `slept_at`. Run before `read_back` takes the watches.
    pub(super) fn record_sleep<const ROW: usize, const COL: usize>(
        &mut self,
        slept_at: Instant,
        wake: Wake,
        watches: &Watches,
        key_active: &Grid<bool, ROW, COL>,
    ) {
        let now = Instant::now();
        let counts = &mut self.counts;
        counts.awake += slept_at - self.woke_at;
        self.woke_at = now;

        let polling = matches!(wake, Wake::Poll);
        if polling && !self.polling {
            counts.polling_entries += 1;
        }
        self.polling = polling;
        let bucket = match wake {
            Wake::Poll => STATS_BUCKETS - 1,
            _ => (0..COL).filter(|&col| watches.has_col(col)).count(),
        };
        counts.asleep[bucket] += now - slept_at;

        match wake {
            Wake::Poll => {}
            Wake::Idle => counts.idle_wakes += 1,
            Wake::Port => counts.port_wakes += 1,
            Wake::Deadline => counts.deadline_wakes += 1,
            Wake::Interrupt => {
                // Only keys that read pressed have CC1 armed.
                let first_absence = watches
                    .iter()
                    .any(|(slot, w)| key_active[w.col][w.row] && COUNTERS[slot].first_absence());
                if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 {
                    counts.unknown_key_wakes += 1;
                } else if watches
                    .iter()
                    .any(|(slot, w)| w.pressed && COUNTERS[slot].confirmed_absence())
                {
                    counts.release_wakes += 1;
                } else if first_absence {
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
        let ms = |d: &[Duration; STATS_BUCKETS]| d.map(|d| d.as_millis());
        info!(
            "ppi stats over {} ms: awake {} us; asleep ms [idle, 1-4 output pins, polling] {:?}",
            (now - self.since).as_millis(),
            c.awake.as_micros(),
            ms(&c.asleep)
        );
        info!(
            "ppi wakes: idle {}, port {}, deadline {}, first absence {}, release {}, unknown key {}, spurious {}, restart waits {}",
            c.idle_wakes,
            c.port_wakes,
            c.deadline_wakes,
            c.first_absence_wakes,
            c.release_wakes,
            c.unknown_key_wakes,
            c.spurious_wakes,
            c.restart_waits
        );
        info!(
            "ppi debounce: presses {}, releases {}, press restarts {}, short taps {}, polling entries {}, rtc overruns {}",
            c.presses, c.releases, c.press_restarts, c.short_taps, c.polling_entries, c.rtc_overruns
        );
        self.since = now;
        self.counts = Counts::default();
    }
}
