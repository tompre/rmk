//! Per-future poll profiling for the main task's `join` tree.
//!
//! Each wrapped future counts its polls and the CPU cycles spent inside them. The DWT cycle
//! counter stops while the CPU sleeps, so the cycles are busy time, interrupts included.
//! Once a minute the root wrapper snapshots every stat, then logs one line per wake at most
//! every `LINE_GAP_MS`, so the USB log buffer can drain; it never wakes the task itself.

use core::future::Future;
use core::pin::Pin;
use core::ptr;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering};
use core::task::{Context, Poll};

use embassy_time::Instant;

const REPORT_INTERVAL_MS: u64 = 60_000;
const CYCLES_PER_US: u32 = 64;
const LINE_GAP_MS: u64 = 20;

pub struct PollStat {
    name: &'static str,
    polls: AtomicU32,
    // Wrapping: one window holds at most 60 s × 64 MHz = 3.84e9 cycles, which fits a u32.
    cycles: AtomicU32,
    max_cycles: AtomicU32,
    // The last window's values, logged while the next window runs.
    last: [AtomicU32; 3],
    next: AtomicPtr<PollStat>,
    registered: AtomicU32,
}

impl PollStat {
    pub const fn new(name: &'static str) -> Self {
        Self {
            name,
            polls: AtomicU32::new(0),
            cycles: AtomicU32::new(0),
            max_cycles: AtomicU32::new(0),
            last: [const { AtomicU32::new(0) }; 3],
            next: AtomicPtr::new(ptr::null_mut()),
            registered: AtomicU32::new(0),
        }
    }
}

static STATS: AtomicPtr<PollStat> = AtomicPtr::new(ptr::null_mut());

fn cycles() -> u32 {
    #[cfg(target_arch = "arm")]
    return cortex_m::peripheral::DWT::cycle_count();
    #[cfg(not(target_arch = "arm"))]
    0
}

pub struct Profiled<F> {
    future: F,
    stat: &'static PollStat,
    root: Option<Report>,
}

struct Report {
    window_start: Instant,
    window_cycles: u32,
    last_wall_us: u64,
    next_line: Instant,
    line: Option<&'static PollStat>,
}

impl<F: Future> Profiled<F> {
    pub fn new(stat: &'static PollStat, future: F) -> Self {
        Self {
            future,
            stat,
            root: None,
        }
    }

    pub fn root(stat: &'static PollStat, future: F) -> Self {
        #[cfg(target_arch = "arm")]
        unsafe {
            let mut p = cortex_m::Peripherals::steal();
            p.DCB.enable_trace();
            p.DWT.enable_cycle_counter();
        }
        Self {
            future,
            stat,
            root: Some(Report {
                window_start: Instant::now(),
                window_cycles: cycles(),
                last_wall_us: 0,
                next_line: Instant::now(),
                line: None,
            }),
        }
    }
}

impl<F: Future> Future for Profiled<F> {
    type Output = F::Output;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<F::Output> {
        // SAFETY: `future` is never moved out of the pinned wrapper.
        let this = unsafe { self.get_unchecked_mut() };
        let stat = this.stat;
        if stat.registered.swap(1, Ordering::Relaxed) == 0 {
            stat.next.store(STATS.load(Ordering::Relaxed), Ordering::Relaxed);
            STATS.store(stat as *const _ as *mut _, Ordering::Relaxed);
        }
        let start = cycles();
        let result = unsafe { Pin::new_unchecked(&mut this.future) }.poll(cx);
        let spent = cycles().wrapping_sub(start);
        stat.polls.fetch_add(1, Ordering::Relaxed);
        stat.cycles.fetch_add(spent, Ordering::Relaxed);
        stat.max_cycles.fetch_max(spent, Ordering::Relaxed);

        if let Some(report) = &mut this.root {
            let elapsed_ms = report.window_start.elapsed().as_millis();
            if elapsed_ms >= REPORT_INTERVAL_MS {
                let busy = cycles().wrapping_sub(report.window_cycles);
                report.last_wall_us = elapsed_ms * 1000;
                info!(
                    "poll profile over {} ms: CPU busy {} µs ({}‰), {} main wakes",
                    elapsed_ms,
                    busy / CYCLES_PER_US,
                    busy as u64 / CYCLES_PER_US as u64 * 1000 / report.last_wall_us,
                    stat.polls.load(Ordering::Relaxed)
                );
                let mut next = STATS.load(Ordering::Relaxed);
                while let Some(s) = unsafe { next.as_ref() } {
                    s.last[0].store(s.polls.swap(0, Ordering::Relaxed), Ordering::Relaxed);
                    s.last[1].store(s.cycles.swap(0, Ordering::Relaxed), Ordering::Relaxed);
                    s.last[2].store(s.max_cycles.swap(0, Ordering::Relaxed), Ordering::Relaxed);
                    next = s.next.load(Ordering::Relaxed);
                }
                report.line = unsafe { STATS.load(Ordering::Relaxed).as_ref() };
                report.next_line = Instant::now() + embassy_time::Duration::from_millis(LINE_GAP_MS);
                report.window_start = Instant::now();
                report.window_cycles = cycles();
            } else if let Some(s) = report.line
                && Instant::now() >= report.next_line
            {
                let [polls, cycles, max] = s.last.each_ref().map(|v| v.load(Ordering::Relaxed));
                info!(
                    "  {}: {} polls, {} µs total ({}‰), {} cycles/poll avg, {} max",
                    s.name,
                    polls,
                    cycles / CYCLES_PER_US,
                    cycles as u64 / CYCLES_PER_US as u64 * 1000 / report.last_wall_us,
                    cycles.checked_div(polls).unwrap_or(0),
                    max
                );
                report.line = unsafe { s.next.load(Ordering::Relaxed).as_ref() };
                report.next_line = Instant::now() + embassy_time::Duration::from_millis(LINE_GAP_MS);
            }
        }
        result
    }
}
