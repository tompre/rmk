//! Per-future poll profiling for the main task's `join` tree.
//!
//! Each wrapped future counts its polls and the CPU cycles spent inside them. The DWT cycle
//! counter stops while the CPU sleeps, so the cycles are busy time, interrupts included.
//! The root wrapper logs every stat once a minute, on the first wake after the window ends,
//! so the profiler never wakes the task itself.

use core::future::Future;
use core::pin::Pin;
use core::ptr;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering};
use core::task::{Context, Poll};

use embassy_time::Instant;

const REPORT_INTERVAL_MS: u64 = 60_000;
const CYCLES_PER_US: u32 = 64;

pub struct PollStat {
    name: &'static str,
    polls: AtomicU32,
    // Wrapping: one window holds at most 60 s × 64 MHz = 3.84e9 cycles, which fits a u32.
    cycles: AtomicU32,
    max_cycles: AtomicU32,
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
    root: Option<(Instant, u32)>,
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
            root: Some((Instant::now(), cycles())),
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

        if let Some((window_start, window_cycles)) = this.root {
            let elapsed_ms = window_start.elapsed().as_millis();
            if elapsed_ms >= REPORT_INTERVAL_MS {
                let busy = cycles().wrapping_sub(window_cycles);
                let wall_us = elapsed_ms * 1000;
                info!(
                    "poll profile over {} ms: CPU busy {} µs ({}‰), {} main wakes",
                    elapsed_ms,
                    busy / CYCLES_PER_US,
                    busy as u64 / CYCLES_PER_US as u64 * 1000 / wall_us,
                    stat.polls.load(Ordering::Relaxed)
                );
                let mut next = STATS.load(Ordering::Relaxed);
                while let Some(s) = unsafe { next.as_ref() } {
                    let polls = s.polls.swap(0, Ordering::Relaxed);
                    let cycles = s.cycles.swap(0, Ordering::Relaxed);
                    let max = s.max_cycles.swap(0, Ordering::Relaxed);
                    info!(
                        "  {}: {} polls, {} µs total ({}‰), {} cycles/poll avg, {} max",
                        s.name,
                        polls,
                        cycles / CYCLES_PER_US,
                        cycles as u64 / CYCLES_PER_US as u64 * 1000 / wall_us,
                        cycles.checked_div(polls).unwrap_or(0),
                        max
                    );
                    next = s.next.load(Ordering::Relaxed);
                }
                // Start the next window after the logging, so its cost lands in no window.
                this.root = Some((Instant::now(), cycles()));
            }
        }
        result
    }
}
