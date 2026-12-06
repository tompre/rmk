//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use core::ops::{BitAnd, BitOr, BitXor, Not};

use embassy_time::Timer;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// The debounce time in milliseconds. A byte is enough: a debounce near 255 ms would already add far too
/// much latency.
const DEBOUNCE_MS: u8 = {
    assert!(
        DEBOUNCE_THRESHOLD <= u8::MAX as u16,
        "the debounce time must be at most 255 ms"
    );
    DEBOUNCE_THRESHOLD as u8
};

/// The debounce state of one key, as a [`KeyWatcher`] gets it. A debouncing key holds the milliseconds
/// left until it changes to the state it reads, as in `DefaultDebouncer`.
#[derive(Clone, Copy)]
pub enum KeyState {
    Released,
    /// Reported released, reads pressed: its press debounces.
    Pressing(u8),
    Pressed,
    /// Reported pressed, reads released: its release debounces.
    Releasing(u8),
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

    /// The milliseconds left of the key's debounce.
    pub fn remaining(&self) -> Option<u8> {
        match self {
            Self::Pressing(ms) | Self::Releasing(ms) => Some(*ms),
            Self::Released | Self::Pressed => None,
        }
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

/// Bits a debounce time up to `DEBOUNCE_MS` needs.
const TIMER_BITS: usize = (u8::BITS - DEBOUNCE_MS.leading_zeros()) as usize;

/// A countdown of the debounce time left for every key, which runs out after `DEBOUNCE_MS`. Only the keys
/// that debounce use theirs. The remaining milliseconds are sliced into bits: bit `b` of a key's time is in
/// plane `b`, so all keys count down together.
pub struct DebounceTimers<const ROW: usize, const WORDS: usize>([KeySet<ROW, WORDS>; TIMER_BITS]);

impl<const ROW: usize, const WORDS: usize> DebounceTimers<ROW, WORDS> {
    const STOPPED: Self = Self([KeySet::EMPTY; TIMER_BITS]);

    /// Count every timer down by `ms`, stopping at zero.
    fn count_down(&mut self, ms: u8) {
        // Every timer runs out within `DEBOUNCE_MS`, so the elapsed time fits the timers.
        let elapsed = ms.min(DEBOUNCE_MS);
        // Subtract like on paper, from the lowest bit up, for all keys at once.
        let mut borrow = KeySet::EMPTY;
        for (b, plane) in self.0.iter_mut().enumerate() {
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
        for plane in &mut self.0 {
            *plane = *plane & !borrow;
        }
    }

    /// The keys whose timer is zero.
    fn run_out(&self) -> KeySet<ROW, WORDS> {
        !self.0.iter().fold(KeySet::EMPTY, |running, &plane| running | plane)
    }

    /// Start the timers of `keys` at `DEBOUNCE_MS`.
    fn start(&mut self, keys: KeySet<ROW, WORDS>) {
        for (b, plane) in self.0.iter_mut().enumerate() {
            *plane = if DEBOUNCE_MS >> b & 1 == 1 {
                *plane | keys
            } else {
                *plane & !keys
            };
        }
    }

    fn remaining(&self, pos: KeyPos) -> u8 {
        (self.0.iter().enumerate()).fold(0, |ms, (b, plane)| ms | (plane.contains(pos) as u8) << b)
    }

    fn set_remaining(&mut self, pos: KeyPos, ms: u8) {
        let ms = ms.min(DEBOUNCE_MS);
        for (b, plane) in self.0.iter_mut().enumerate() {
            plane.set(pos, ms >> b & 1 == 1);
        }
    }
}

/// The debounce state of every key, as `DefaultDebouncer` keeps it: a key changes once it has read
/// differently from its reported state for `DEBOUNCE_MS`.
pub struct KeyStates<const ROW: usize, const WORDS: usize> {
    /// The keys reported pressed.
    pressed: KeySet<ROW, WORDS>,
    /// The keys read pressed at the last scan. A key in only one of `pressed` and `active` debounces.
    active: KeySet<ROW, WORDS>,
    timers: DebounceTimers<ROW, WORDS>,
}

impl<const ROW: usize, const WORDS: usize> KeyStates<ROW, WORDS> {
    const RELEASED: Self = Self {
        pressed: KeySet::EMPTY,
        active: KeySet::EMPTY,
        timers: DebounceTimers::STOPPED,
    };

    fn pressed(&self, pos: KeyPos) -> bool {
        self.pressed.contains(pos)
    }

    fn all_released(&self) -> bool {
        (self.pressed | self.active).is_empty()
    }

    /// Debounce every key on its new reading and return the keys that changed.
    fn debounce(&mut self, key_active: KeySet<ROW, WORDS>) -> KeySet<ROW, WORDS> {
        // A debounce ends once its timer runs out, even if this reading went back: the key watcher may
        // have ended it while the CPU slept, before this reading.
        let ended = (self.pressed ^ self.active) & self.timers.run_out();
        self.pressed = self.pressed ^ ended;
        // A reading that differs from the reported state starts a debounce, unless one runs already; one
        // that matches ends it.
        let debouncing = self.pressed ^ self.active;
        self.timers.start((self.pressed ^ key_active) & !debouncing);
        self.active = key_active;
        ended
    }

    /// The keys that aren't released: they debounce or are held.
    fn needing_watch(&self) -> impl Iterator<Item = (KeyPos, KeyState)> + '_ {
        (self.pressed | self.active).iter().map(|pos| {
            let remaining = self.timers.remaining(pos);
            let key = match (self.pressed.contains(pos), self.active.contains(pos)) {
                (true, true) => KeyState::Pressed,
                (true, false) => KeyState::Releasing(remaining),
                (false, _) => KeyState::Pressing(remaining),
            };
            (pos, key)
        })
    }

    fn count_down(&mut self, ms: u8) {
        self.timers.count_down(ms);
    }

    /// Take what the hardware sampled for a key.
    fn update(&mut self, Sample { pos, remaining }: Sample) {
        self.active.set(pos, self.pressed.contains(pos) != remaining.is_some());
        if let Some(ms) = remaining {
            self.timers.set_remaining(pos, ms);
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
    fn add(&mut self, pos: KeyPos, key: KeyState) -> bool;

    /// Load the keys' debounce state into the hardware and let it watch them while the CPU sleeps, until a
    /// watched key may have changed or a new key is pressed. Then return what the hardware sampled for
    /// each added key. Dropping the future undoes the wiring.
    async fn watch(self) -> impl IntoIterator<Item = Sample>;
}

/// What the hardware sampled for a watched key. It is all a key watcher can report: the matrix alone
/// decides when a key changes.
pub struct Sample {
    pub pos: KeyPos,
    /// The milliseconds left of the key's debounce, as in [`KeyState`], or `None` if it reads its
    /// reported state.
    pub remaining: Option<u8>,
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
    keys: KeyStates<ROW, WORDS>,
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
            keys: KeyStates::RELEASED,
        }
    }

    /// Debounce every key on its new reading and report the keys that changed.
    async fn debounce(&mut self, key_active: KeySet<ROW, WORDS>) {
        for pos in self.keys.debounce(key_active).iter() {
            let (row, col) = (pos.row as usize + ROW_OFFSET, pos.col as usize + COL_OFFSET);
            publish_event_async(KeyboardEvent::key(row as u8, col as u8, self.keys.pressed(pos))).await;
        }
    }

    /// Wait for the next change. Sleep until any key is pressed if all keys are released. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if self.keys.all_released() {
            return self.driver.wait_for_any_key().await;
        }
        let mut key_watcher = self.driver.key_watcher();
        if !self.keys.needing_watch().all(|(pos, key)| key_watcher.add(pos, key)) {
            // The timers count whole milliseconds. Counting the least time slept only delays a debounce, it
            // never ends one early.
            Timer::after_millis(1).await;
            return self.keys.count_down(1);
        }
        // Every debouncing key is watched, so the samples update every timer in use.
        for sample in key_watcher.watch().await {
            self.keys.update(sample);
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

    fn timers_started_for(pos: KeyPos) -> DebounceTimers<4, 1> {
        let mut timers = DebounceTimers::STOPPED;
        let mut keys = KeySet::EMPTY;
        keys.set(pos, true);
        timers.start(keys);
        timers
    }

    #[test]
    fn timer_runs_out_after_the_debounce_time_and_stays_out() {
        let mut timers = timers_started_for(A);
        assert_eq!(timers.remaining(A), DEBOUNCE_MS);
        timers.count_down(DEBOUNCE_MS - 1);
        assert!(!timers.run_out().contains(A));
        assert_eq!(timers.remaining(A), 1);
        timers.count_down(1);
        assert!(timers.run_out().contains(A));
        timers.count_down(DEBOUNCE_MS);
        assert!(timers.run_out().contains(A));
    }

    #[test]
    fn timer_runs_out_after_a_long_sleep() {
        let mut timers = timers_started_for(A);
        timers.count_down(u8::MAX);
        assert!(timers.run_out().contains(A));
    }

    #[test]
    fn timer_set_to_a_remaining_time_counts_down_from_it() {
        let mut timers = timers_started_for(A);
        timers.set_remaining(B, 5);
        timers.count_down(4);
        assert!(!timers.run_out().contains(B));
        assert_eq!(timers.remaining(A), DEBOUNCE_MS - 4);
        timers.count_down(1);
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
