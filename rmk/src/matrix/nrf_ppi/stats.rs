//! Measurements for checking the PPI matrix on hardware. None of this is needed for scanning: the
//! matrix calls these hooks and logs a summary every `STATS_INTERVAL`.

use embassy_nrf::pac;
use embassy_time::{Duration, Instant};

use crate::debounce::KeyState;

use super::{
    CONFIRMED_ABSENCE, COUNTERS, EGU_UNKNOWN_KEY, FIRST_ABSENCE, Grid, WatchState, MAX_WATCHED, RTC_CC_WINDOW_END, Watches,
};

/// The matrix logs its stats at the first wake after this much time.
const STATS_INTERVAL: Duration = Duration::from_secs(10);
/// Stats buckets: idle or 0 keys, 1–4 output pins or keys, and polling or 5+ keys.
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
    /// Time with 0–4 and with 5 or more keys down.
    keys_down: [Duration; STATS_BUCKETS],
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
    /// Shortest and longest time from first absence to confirmed release.
    release_ms: Option<(u64, u64)>,
}

pub(super) struct Stats {
    since: Instant,
    /// End of the last sleep, where the matrix started running on the CPU.
    woke_at: Instant,
    /// When each held key's first absence woke the CPU. Kept across log intervals.
    absent_since: [Option<Instant>; MAX_WATCHED],
    counts: Counts,
}

impl Stats {
    pub(super) fn new() -> Self {
        let now = Instant::now();
        Self {
            since: now,
            woke_at: now,
            absent_since: [None; MAX_WATCHED],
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

    /// A key read present, so a later release is timed from its next first absence.
    pub(super) fn record_present(&mut self, slot: usize) {
        self.absent_since[slot] = None;
    }

    pub(super) fn record_press_restart(&mut self) {
        self.counts.press_restarts += 1;
    }

    pub(super) fn record_short_tap(&mut self) {
        self.counts.short_taps += 1;
    }

    pub(super) fn record_polling_entry(&mut self) {
        self.counts.polling_entries += 1;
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

    /// Account a sleep that started at `slept_at`. Run before `update` clears the hardware events.
    pub(super) fn record_sleep<const ROW: usize, const COL: usize>(
        &mut self,
        slept_at: Instant,
        wake: Wake,
        watches: &Watches,
        key_active: &Grid<bool, ROW, COL>,
        key_states: &Grid<KeyState, ROW, COL>,
    ) {
        let now = Instant::now();
        let counts = &mut self.counts;
        counts.awake += slept_at - self.woke_at;
        self.woke_at = now;

        let bucket = match wake {
            Wake::Poll => STATS_BUCKETS - 1,
            _ => (0..COL).filter(|&col| watches.has_col(col)).count(),
        };
        counts.asleep[bucket] += now - slept_at;
        let down = key_active
            .iter()
            .flatten()
            .zip(key_states.iter().flatten())
            .filter(|&(&key_active, key_state)| key_active || key_state.pressed)
            .count();
        counts.keys_down[down.min(STATS_BUCKETS - 1)] += now - slept_at;

        match wake {
            Wake::Poll => {}
            Wake::Idle => counts.idle_wakes += 1,
            Wake::Port => counts.port_wakes += 1,
            Wake::Deadline => counts.deadline_wakes += 1,
            Wake::Interrupt => {
                // Only keys that read pressed have CC1 armed.
                let mut first_absence = false;
                for (slot, watch) in watches.iter() {
                    if key_active[watch.col][watch.row] && COUNTERS[slot].first_absence() {
                        first_absence = true;
                        if watch.state == WatchState::Pressed {
                            self.absent_since[slot] = Some(now);
                        }
                    }
                }
                if pac::EGU1.events_triggered(EGU_UNKNOWN_KEY).read() != 0 {
                    counts.unknown_key_wakes += 1;
                } else if watches
                    .iter()
                    .any(|(slot, w)| w.state == WatchState::Pressed && COUNTERS[slot].confirmed_absence())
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

    /// Check how long the hardware took from first absence to confirmed release, which should be one
    /// cycle per sample.
    pub(super) fn record_release(&mut self, slot: usize, now: Instant) {
        let Some(since) = self.absent_since[slot].take() else {
            return;
        };
        let ms = (now - since).as_millis();
        let expected = u64::from(CONFIRMED_ABSENCE - FIRST_ABSENCE);
        if ms.abs_diff(expected) > 3 {
            warn!(
                "ppi: release confirmed {} ms after first absence, expected ~{}",
                ms, expected
            );
        }
        let (min, max) = self.counts.release_ms.unwrap_or((ms, ms));
        self.counts.release_ms = Some((min.min(ms), max.max(ms)));
    }

    pub(super) fn log_if_due(&mut self) {
        let now = Instant::now();
        if now < self.since + STATS_INTERVAL {
            return;
        }
        let c = &self.counts;
        let ms = |d: &[Duration; STATS_BUCKETS]| d.map(|d| d.as_millis());
        info!(
            "ppi stats over {} ms: awake {} us; asleep ms [idle, 1-4 output pins, polling] {:?}; keys down ms [0-4, 5+] {:?}",
            (now - self.since).as_millis(),
            c.awake.as_micros(),
            ms(&c.asleep),
            ms(&c.keys_down)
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
        let (min, max) = c.release_ms.unwrap_or_default();
        info!(
            "ppi debounce: presses {}, releases {}, press restarts {}, short taps {}, polling entries {}, rtc overruns {}, release after first absence {}-{} ms (expect ~{})",
            c.presses,
            c.releases,
            c.press_restarts,
            c.short_taps,
            c.polling_entries,
            c.rtc_overruns,
            min,
            max,
            CONFIRMED_ABSENCE - FIRST_ABSENCE
        );
        self.since = now;
        self.counts = Counts::default();
    }
}
