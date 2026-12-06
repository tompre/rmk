//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use core::num::NonZeroU16;
use core::ops::{BitAnd, BitOr, BitXor, Not};

use embassy_time::{Duration, Instant, Timer};

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

const SCAN_INTERVAL: Duration = Duration::from_micros(crate::MATRIX_SCAN_INTERVAL_US as u64);

/// The debounce state of one key, as a [`KeyWatcher`] gets it. A debouncing key holds when it started to
/// read differently from its reported state, and changes once that is `DEBOUNCE_THRESHOLD` ms ago, as in
/// `DefaultDebouncer`.
#[derive(Clone, Copy)]
pub enum KeyState {
    Released,
    /// Reported released, reads pressed since the time: its press debounces.
    Pressing(Millis),
    Pressed,
    /// Reported pressed, reads released since the time: its release debounces.
    Releasing(Millis),
}

impl KeyState {
    /// Reported pressed.
    pub fn pressed(&self) -> bool {
        matches!(self, Self::Pressed | Self::Releasing(_))
    }

    /// Read pressed at the last scan.
    pub fn active(&self) -> bool {
        matches!(self, Self::Pressing(_) | Self::Pressed)
    }

    /// When the key started to read differently from its reported state.
    pub fn changed_at(&self) -> Option<Millis> {
        match self {
            Self::Pressing(at) | Self::Releasing(at) => Some(*at),
            Self::Released | Self::Pressed => None,
        }
    }
}

/// A time in milliseconds that wraps every ~65 s, as in `DefaultDebouncer`. It is never 0, so a
/// [`KeyState`] holding one fits in 4 bytes. It times only debounces, which end long before a wrap.
#[derive(Clone, Copy)]
pub struct Millis(NonZeroU16);

impl Millis {
    pub fn now() -> Self {
        Self::new(Instant::now().as_millis() as u16)
    }

    /// `ms` milliseconds before `self`.
    pub fn minus(self, ms: u16) -> Self {
        Self::new(self.0.get().wrapping_sub(ms))
    }

    /// Milliseconds from `earlier` to `self`.
    pub fn since(self, earlier: Self) -> u16 {
        self.0.get().wrapping_sub(earlier.0.get())
    }

    /// Takes 0 as 1, which puts a debounce 1 ms off once per wrap.
    fn new(ms: u16) -> Self {
        Self(NonZeroU16::new(ms).unwrap_or(NonZeroU16::MIN))
    }
}

/// A set of keys with one bit per key, so the matrix can update all keys with a few word operations. Key
/// `(row, col)` is bit `col * ROW + row`. `WORDS` must hold `ROW * COL` bits.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct KeySet<const ROW: usize, const WORDS: usize>([u32; WORDS]);

impl<const ROW: usize, const WORDS: usize> KeySet<ROW, WORDS> {
    pub const EMPTY: Self = Self([0; WORDS]);
    /// Also holds bits past the last key. Combine it with a set of real keys before iterating.
    pub const ALL: Self = Self([!0; WORDS]);

    pub fn contains(&self, pos: KeyPos) -> bool {
        let (word, bit) = Self::locate(pos);
        self.0[word] & bit != 0
    }

    pub fn set(&mut self, pos: KeyPos, contained: bool) {
        let (word, bit) = Self::locate(pos);
        if contained {
            self.0[word] |= bit;
        } else {
            self.0[word] &= !bit;
        }
    }

    pub fn is_empty(&self) -> bool {
        *self == Self::EMPTY
    }

    pub fn iter(self) -> impl Iterator<Item = KeyPos> {
        self.0.into_iter().enumerate().flat_map(|(word, mut bits)| {
            core::iter::from_fn(move || {
                let bit = (bits != 0).then(|| bits.trailing_zeros() as usize)?;
                bits &= bits - 1;
                let key = word * u32::BITS as usize + bit;
                Some(KeyPos {
                    row: (key % ROW) as u8,
                    col: (key / ROW) as u8,
                })
            })
        })
    }

    fn locate(pos: KeyPos) -> (usize, u32) {
        let key = pos.col as usize * ROW + pos.row as usize;
        (key / u32::BITS as usize, 1 << (key % u32::BITS as usize))
    }
}

impl<const ROW: usize, const WORDS: usize> BitAnd for KeySet<ROW, WORDS> {
    type Output = Self;
    fn bitand(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] & other.0[i]))
    }
}

impl<const ROW: usize, const WORDS: usize> BitOr for KeySet<ROW, WORDS> {
    type Output = Self;
    fn bitor(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] | other.0[i]))
    }
}

impl<const ROW: usize, const WORDS: usize> BitXor for KeySet<ROW, WORDS> {
    type Output = Self;
    fn bitxor(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] ^ other.0[i]))
    }
}

impl<const ROW: usize, const WORDS: usize> Not for KeySet<ROW, WORDS> {
    type Output = Self;
    fn not(self) -> Self {
        Self(self.0.map(|bits| !bits))
    }
}

/// Bits a debounce time up to `DEBOUNCE_THRESHOLD` ms needs.
const TIMER_BITS: usize = (u16::BITS - DEBOUNCE_THRESHOLD.leading_zeros()) as usize;

/// A countdown of the debounce time left for every key, which runs out after `DEBOUNCE_THRESHOLD` ms.
/// Only the keys that debounce use theirs.
pub struct DebounceTimers<const ROW: usize, const WORDS: usize> {
    /// The remaining milliseconds of every key, sliced into bits: bit `b` of a key's time is in
    /// `planes[b]`, so all keys count down together.
    planes: [KeySet<ROW, WORDS>; TIMER_BITS],
    /// When the timers last counted down.
    counted_at: Millis,
}

impl<const ROW: usize, const WORDS: usize> DebounceTimers<ROW, WORDS> {
    fn new() -> Self {
        Self {
            planes: [KeySet::EMPTY; TIMER_BITS],
            counted_at: Millis::now(),
        }
    }

    /// Count every timer down by the time since the last count, stopping at zero.
    fn count_to(&mut self, now: Millis) {
        // Every timer runs out within `DEBOUNCE_THRESHOLD` ms, so the elapsed time fits the timers.
        let elapsed = now.since(self.counted_at).min(DEBOUNCE_THRESHOLD);
        self.counted_at = now;
        // Subtract like on paper, from the lowest bit up, for all keys at once.
        let mut borrow = KeySet::EMPTY;
        for (b, plane) in self.planes.iter_mut().enumerate() {
            let subtrahend = if elapsed >> b & 1 == 1 {
                KeySet::ALL
            } else {
                KeySet::EMPTY
            };
            let minuend = *plane;
            *plane = minuend ^ subtrahend ^ borrow;
            borrow = (!minuend & (subtrahend | borrow)) | (subtrahend & borrow);
        }
        // A borrow out of the top bit means the timer would go below zero.
        for plane in &mut self.planes {
            *plane = *plane & !borrow;
        }
    }

    /// The keys whose timer is zero.
    fn run_out(&self) -> KeySet<ROW, WORDS> {
        !self
            .planes
            .iter()
            .fold(KeySet::EMPTY, |running, &plane| running | plane)
    }

    /// Start the timers of `keys` at `DEBOUNCE_THRESHOLD` ms.
    fn start(&mut self, keys: KeySet<ROW, WORDS>) {
        for (b, plane) in self.planes.iter_mut().enumerate() {
            *plane = if DEBOUNCE_THRESHOLD >> b & 1 == 1 {
                *plane | keys
            } else {
                *plane & !keys
            };
        }
    }

    /// When the key's timer started.
    fn started_at(&self, pos: KeyPos) -> Millis {
        let remaining =
            (self.planes.iter().enumerate()).fold(0, |ms, (b, plane)| ms | (plane.contains(pos) as u16) << b);
        self.counted_at.minus(DEBOUNCE_THRESHOLD - remaining)
    }

    /// Restart the key's timer as if it started at `at`, which is no later than the last count.
    fn start_at(&mut self, pos: KeyPos, at: Millis) {
        let remaining = DEBOUNCE_THRESHOLD.saturating_sub(self.counted_at.since(at));
        for (b, plane) in self.planes.iter_mut().enumerate() {
            plane.set(pos, remaining >> b & 1 == 1);
        }
    }
}

/// Drives the matrix pins: scans the keys, sleeps until a key is pressed, and hands held keys to a
/// [`KeyWatcher`] that keeps debouncing them in hardware while the CPU sleeps.
pub trait WatchedMatrixDriver<const ROW: usize, const COL: usize> {
    /// Read which keys are active.
    fn scan<const WORDS: usize>(&mut self) -> KeySet<ROW, WORDS>;

    /// Sleep until any key is pressed.
    async fn wait_for_any_key(&mut self);

    /// Create a key watcher without keys.
    fn key_watcher(&mut self) -> Self::KeyWatcher<'_>;

    type KeyWatcher<'a>: KeyWatcher
    where
        Self: 'a;
}

/// Debounces the keys added to it in hardware while the CPU sleeps.
pub trait KeyWatcher {
    /// Add a key with its debounce state, or return `false` if the hardware can't watch it together with
    /// the keys added so far.
    fn add(&mut self, pos: KeyPos, key: &KeyState) -> bool;

    /// Load the keys' debounce state into the hardware and let it watch them while the CPU sleeps, until a
    /// watched key may have changed or a new key is pressed. Then return what the hardware sampled for
    /// each added key. Dropping the future undoes the wiring.
    async fn watch(self) -> impl IntoIterator<Item = Sample>;
}

/// What the hardware sampled for a watched key. It is all a key watcher can report: the matrix alone
/// decides when a key changes.
pub struct Sample {
    pub pos: KeyPos,
    /// When the key started to read differently from its reported state, as in [`KeyState`].
    pub changed_at: Option<Millis>,
}

/// `WORDS` must hold `ROW * COL` bits, one per key.
pub struct WatchedMatrix<
    D,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize = 0,
    const COL_OFFSET: usize = 0,
> {
    driver: D,
    /// The keys reported pressed.
    pressed: KeySet<ROW, WORDS>,
    /// The keys read pressed at the last scan. A key in only one of `pressed` and `active` debounces.
    active: KeySet<ROW, WORDS>,
    timers: DebounceTimers<ROW, WORDS>,
}

impl<
    D: WatchedMatrixDriver<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> WatchedMatrix<D, ROW, COL, WORDS, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(driver: D) -> Self {
        const {
            assert!(
                ROW * COL <= WORDS * u32::BITS as usize,
                "WORDS must hold one bit per key"
            )
        };
        Self {
            driver,
            pressed: KeySet::EMPTY,
            active: KeySet::EMPTY,
            timers: DebounceTimers::new(),
        }
    }

    /// Debounce every key on its new reading like `DefaultDebouncer`: a key changes once it has read
    /// differently from its reported state for `DEBOUNCE_THRESHOLD` ms.
    async fn debounce(&mut self, key_active: KeySet<ROW, WORDS>) {
        self.timers.count_to(Millis::now());
        // A debounce ends once it has run for `DEBOUNCE_THRESHOLD` ms, even if this reading went back:
        // the key watcher may have ended it while the CPU slept, before this reading.
        let ended = (self.pressed ^ self.active) & self.timers.run_out();
        self.pressed = self.pressed ^ ended;
        for pos in ended.iter() {
            let (row, col) = (pos.row as usize + ROW_OFFSET, pos.col as usize + COL_OFFSET);
            publish_event_async(KeyboardEvent::key(row as u8, col as u8, self.pressed.contains(pos))).await;
        }
        // A reading that differs from the reported state starts a debounce, unless one runs already; one
        // that matches ends it.
        let debouncing = self.pressed ^ self.active;
        self.timers.start((self.pressed ^ key_active) & !debouncing);
        self.active = key_active;
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        // A key that isn't released is debouncing or held.
        let watched = self.pressed | self.active;
        if watched.is_empty() {
            return self.driver.wait_for_any_key().await;
        }
        let mut key_watcher = self.driver.key_watcher();
        for pos in watched.iter() {
            let key = match (self.pressed.contains(pos), self.active.contains(pos)) {
                (false, false) => KeyState::Released,
                (false, true) => KeyState::Pressing(self.timers.started_at(pos)),
                (true, true) => KeyState::Pressed,
                (true, false) => KeyState::Releasing(self.timers.started_at(pos)),
            };
            if !key_watcher.add(pos, &key) {
                return Timer::after(SCAN_INTERVAL).await;
            }
        }
        let samples = key_watcher.watch().await;
        self.timers.count_to(Millis::now());
        for Sample { pos, changed_at } in samples {
            self.active.set(pos, self.pressed.contains(pos) != changed_at.is_some());
            if let Some(at) = changed_at {
                self.timers.start_at(pos, at);
            }
        }
    }
}

impl<
    D: WatchedMatrixDriver<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> Runnable for WatchedMatrix<D, ROW, COL, WORDS, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let key_active = self.driver.scan();
            self.debounce(key_active).await;
            self.wait().await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: KeyPos = KeyPos { row: 1, col: 2 };
    const B: KeyPos = KeyPos { row: 3, col: 4 };

    fn timers_at(ms: u16) -> DebounceTimers<4, 1> {
        DebounceTimers {
            planes: [KeySet::EMPTY; TIMER_BITS],
            counted_at: Millis::new(ms),
        }
    }

    #[test]
    fn timer_runs_out_after_the_debounce_threshold_and_stays_out() {
        let mut timers = timers_at(100);
        let mut keys = KeySet::EMPTY;
        keys.set(A, true);
        timers.start(keys);
        timers.count_to(Millis::new(100 + DEBOUNCE_THRESHOLD - 1));
        assert!(!timers.run_out().contains(A));
        assert_eq!(timers.started_at(A).since(Millis::new(100)), 0);
        timers.count_to(Millis::new(100 + DEBOUNCE_THRESHOLD));
        assert!(timers.run_out().contains(A));
        timers.count_to(Millis::new(5000));
        assert!(timers.run_out().contains(A));
    }

    #[test]
    fn timer_runs_out_after_a_long_sleep() {
        let mut timers = timers_at(100);
        let mut keys = KeySet::EMPTY;
        keys.set(A, true);
        timers.start(keys);
        timers.count_to(Millis::new(100 + 3 * DEBOUNCE_THRESHOLD));
        assert!(timers.run_out().contains(A));
    }

    #[test]
    fn timer_started_in_the_past_counts_from_then() {
        let mut timers = timers_at(100);
        timers.start_at(B, Millis::new(95));
        assert_eq!(timers.started_at(B).since(Millis::new(95)), 0);
        timers.count_to(Millis::new(95 + DEBOUNCE_THRESHOLD - 1));
        assert!(!timers.run_out().contains(B));
        timers.count_to(Millis::new(95 + DEBOUNCE_THRESHOLD));
        assert!(timers.run_out().contains(B));
    }

    #[test]
    fn key_set_iterates_its_keys_in_order() {
        let mut keys = KeySet::<4, 1>::EMPTY;
        keys.set(B, true);
        keys.set(A, true);
        let positions: heapless::Vec<KeyPos, 2> = keys.iter().collect();
        assert_eq!(positions, [A, B]);
    }
}
