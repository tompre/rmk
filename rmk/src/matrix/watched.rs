//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use core::ops::{BitOr, Index, IndexMut};

use embassy_time::Timer;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// The debounce time in milliseconds. A byte is enough: a debounce near 255 ms would already add far too
/// much latency.
const DEBOUNCE_MS: u8 = {
    core::assert!(
        DEBOUNCE_THRESHOLD <= u8::MAX as u16,
        "the debounce time must be at most 255 ms"
    );
    DEBOUNCE_THRESHOLD as u8
};

/// A key as one number, `col * ROW + row`, so key state can live in bit sets and flat arrays. A byte is
/// enough: no keyboard half has more than 256 keys.
#[derive(Clone, Copy, PartialEq, Debug)]
struct KeyIndex<const ROW: usize>(u8);

impl<const ROW: usize> From<KeyIndex<ROW>> for KeyPos {
    #[inline(always)]
    fn from(KeyIndex(index): KeyIndex<ROW>) -> Self {
        KeyPos {
            row: (index as usize % ROW) as u8,
            col: (index as usize / ROW) as u8,
        }
    }
}

impl<const ROW: usize> From<KeyPos> for KeyIndex<ROW> {
    #[inline(always)]
    fn from(pos: KeyPos) -> Self {
        Self((pos.col as usize * ROW + pos.row as usize) as u8)
    }
}

/// A set of keys with one bit per key: key `i` is bit `i`. `WORDS` must hold `ROW * COL` bits.
#[derive(Clone, Copy, PartialEq)]
pub struct KeySet<const ROW: usize, const WORDS: usize>([u32; WORDS]);

impl<const ROW: usize, const WORDS: usize> KeySet<ROW, WORDS> {
    const EMPTY: Self = Self([0; WORDS]);

    #[inline(always)]
    fn set(&mut self, key: KeyIndex<ROW>, contained: bool) {
        let (word, bit) = Self::locate(key);
        if contained {
            self.0[word] |= bit;
        } else {
            self.0[word] &= !bit;
        }
    }

    #[inline(always)]
    fn iter(self) -> impl Iterator<Item = KeyIndex<ROW>> {
        self.0.into_iter().enumerate().flat_map(|(word, mut bits)| {
            core::iter::from_fn(move || {
                let bit = (bits != 0).then(|| bits.trailing_zeros())?;
                bits &= bits - 1;
                Some(KeyIndex((word as u32 * u32::BITS + bit) as u8))
            })
        })
    }

    #[inline(always)]
    fn locate(KeyIndex(index): KeyIndex<ROW>) -> (usize, u32) {
        (index as usize / u32::BITS as usize, 1 << (index as u32 % u32::BITS))
    }
}

impl<const ROW: usize, const WORDS: usize> Index<KeyIndex<ROW>> for KeySet<ROW, WORDS> {
    type Output = bool;

    /// Whether the set contains the key. A bit has no address, so the result points to a constant.
    #[inline(always)]
    fn index(&self, key: KeyIndex<ROW>) -> &bool {
        let (word, bit) = Self::locate(key);
        if self.0[word] & bit != 0 { &true } else { &false }
    }
}

impl<const ROW: usize, const WORDS: usize> BitOr for KeySet<ROW, WORDS> {
    type Output = Self;
    #[inline(always)]
    fn bitor(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] | other.0[i]))
    }
}

/// The milliseconds left until each debouncing key changes. `[col][row]` flattens to key `col * ROW + row`.
struct Timers<const ROW: usize, const COL: usize>([[u8; ROW]; COL]);

impl<const ROW: usize, const COL: usize> Index<KeyIndex<ROW>> for Timers<ROW, COL> {
    type Output = u8;

    #[inline(always)]
    fn index(&self, KeyIndex(index): KeyIndex<ROW>) -> &u8 {
        &self.0.as_flattened()[index as usize]
    }
}

impl<const ROW: usize, const COL: usize> IndexMut<KeyIndex<ROW>> for Timers<ROW, COL> {
    #[inline(always)]
    fn index_mut(&mut self, KeyIndex(index): KeyIndex<ROW>) -> &mut u8 {
        &mut self.0.as_flattened_mut()[index as usize]
    }
}

/// The debounce state of every key, as in `DefaultDebouncer`: a key changes to the state it reads once
/// it has read differently from its reported state for `DEBOUNCE_MS`.
struct KeyStates<const ROW: usize, const COL: usize, const WORDS: usize> {
    /// The keys read pressed at the last scan.
    active: KeySet<ROW, WORDS>,
    /// The keys that read differently from their reported state. A key is reported pressed if it is in
    /// exactly one of `active` and `debouncing`.
    debouncing: KeySet<ROW, WORDS>,
    time_left: Timers<ROW, COL>,
}

impl<const ROW: usize, const COL: usize, const WORDS: usize> KeyStates<ROW, COL, WORDS> {
    const RELEASED: Self = {
        core::assert!(ROW * COL <= u8::MAX as usize + 1, "a matrix can have at most 256 keys");
        core::assert!(ROW * COL <= WORDS * u32::BITS as usize, "WORDS must hold one bit per key");
        Self {
            active: KeySet::EMPTY,
            debouncing: KeySet::EMPTY,
            time_left: Timers([[0; ROW]; COL]),
        }
    };

    /// Every key in index order, which is the order of `[[_; ROW]; COL]` flattened.
    #[inline(always)]
    fn keys() -> impl Iterator<Item = KeyIndex<ROW>> {
        (0..ROW * COL).map(|index| KeyIndex(index as u8))
    }

    fn all_released(&self) -> bool {
        self.active | self.debouncing == KeySet::EMPTY
    }

    /// The keys that aren't released: they debounce or are held.
    fn needing_watch(&self) -> impl Iterator<Item = (KeyPos, WatchedKey)> + '_ {
        (self.active | self.debouncing).iter().map(|key| {
            let time_left = self.time_left[key];
            let watched = match (self.pressed(key), self.debouncing[key]) {
                (true, false) => WatchedKey::Held,
                (true, true) => WatchedKey::Releasing(time_left),
                (false, _) => WatchedKey::Pressing(time_left),
            };
            (key.into(), watched)
        })
    }

    /// Debounce the key on a new reading. Returns whether it is pressed now if it changed.
    fn update(&mut self, key: KeyIndex<ROW>, active: bool) -> Option<bool> {
        let time_left = &mut self.time_left[key];
        let debouncing = self.debouncing[key];
        // A debounce ends once its time runs out, even if this reading went back: the key watcher may have
        // ended it while the CPU slept, before this reading.
        let changed = debouncing && *time_left == 0;
        let pressed = (self.active[key] != debouncing) != changed;
        // A reading that differs from the reported state starts a debounce, unless one runs already; one
        // that matches ends it.
        if active != pressed && (!debouncing || changed) {
            *time_left = DEBOUNCE_MS;
        }
        self.active.set(key, active);
        self.debouncing.set(key, active != pressed);
        changed.then_some(pressed)
    }

    /// Count every debounce down by `ms`, stopping at zero.
    fn count_down(&mut self, ms: u8) {
        for key in self.debouncing.iter() {
            self.time_left[key] = self.time_left[key].saturating_sub(ms);
        }
    }

    /// Take what the key watcher sampled for a key: `None` if it reads its reported state, or the
    /// milliseconds left until it changes. A debounce that ran out changes the key at the next update.
    fn set_time_left(&mut self, key: KeyIndex<ROW>, time_left: Option<u8>) {
        let pressed = self.pressed(key);
        self.debouncing.set(key, time_left.is_some());
        self.active.set(key, pressed != time_left.is_some());
        if let Some(ms) = time_left {
            self.time_left[key] = ms;
        }
    }

    #[inline(always)]
    fn pressed(&self, key: KeyIndex<ROW>) -> bool {
        self.active[key] != self.debouncing[key]
    }
}

/// A key the key watcher watches: held, or debouncing with the milliseconds left until it changes.
#[derive(Clone, Copy)]
pub enum WatchedKey {
    Held,
    /// Reported released, reads pressed.
    Pressing(u8),
    /// Reported pressed, reads released.
    Releasing(u8),
}

impl WatchedKey {
    /// Reported pressed.
    pub fn pressed(self) -> bool {
        matches!(self, Self::Held | Self::Releasing(_))
    }

    /// Read pressed at the last scan.
    pub fn active(self) -> bool {
        matches!(self, Self::Held | Self::Pressing(_))
    }
}

/// The hardware can't watch a key together with the keys added before it.
#[derive(Debug)]
pub struct WatcherFull;

/// Drives the matrix pins: scans the keys, sleeps until a key is pressed, and hands held keys to a
/// [`KeyWatcher`] that keeps debouncing them in hardware while the CPU sleeps.
pub trait WatchedMatrixDriver<const ROW: usize, const WORDS: usize> {
    /// Read which keys are active.
    fn scan(&mut self) -> KeySet<ROW, WORDS>;

    /// Sleep until any key is pressed.
    async fn wait_for_any_key(&mut self);

    /// Create a key watcher without keys.
    fn key_watcher(&mut self) -> Self::KeyWatcher<'_>;

    type KeyWatcher<'a>: KeyWatcher
    where
        Self: 'a;
}

/// Debounces the keys added to it in hardware while the CPU sleeps.
pub trait KeyWatcher: Sized {
    fn add(self, pos: KeyPos, key: WatchedKey) -> Result<Self, WatcherFull>;

    /// Let the hardware watch the keys while the CPU sleeps, until a watched key may have changed or a new
    /// key is pressed. Then return for each key `None` if it reads its reported state, or the milliseconds
    /// left until it changes: the matrix alone changes the reported state. Dropping the future undoes the
    /// wiring.
    async fn watch(self) -> impl IntoIterator<Item = (KeyPos, Option<u8>)>;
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
    keys: KeyStates<ROW, COL, WORDS>,
}

impl<
    D: WatchedMatrixDriver<ROW, WORDS>,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> WatchedMatrix<D, ROW, COL, WORDS, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(driver: D) -> Self {
        Self {
            driver,
            keys: KeyStates::RELEASED,
        }
    }

    /// Debounce every key on its new reading and report the keys that changed.
    async fn debounce(&mut self, active: KeySet<ROW, WORDS>) {
        for key in KeyStates::<ROW, COL, WORDS>::keys() {
            if let Some(pressed) = self.keys.update(key, active[key]) {
                let pos = KeyPos::from(key);
                let (row, col) = (pos.row as usize + ROW_OFFSET, pos.col as usize + COL_OFFSET);
                publish_event_async(KeyboardEvent::key(row as u8, col as u8, pressed)).await;
            }
        }
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if self.keys.all_released() {
            return self.driver.wait_for_any_key().await;
        }
        let added = (self.keys.needing_watch())
            .try_fold(self.driver.key_watcher(), |watcher, (pos, key)| watcher.add(pos, key));
        let Ok(key_watcher) = added else {
            // The time left counts whole milliseconds. Counting the least time slept only delays a
            // debounce, it never ends one early.
            Timer::after_millis(1).await;
            return self.keys.count_down(1);
        };
        for (pos, time_left) in key_watcher.watch().await {
            self.keys.set_time_left(pos.into(), time_left);
        }
    }
}

impl<
    D: WatchedMatrixDriver<ROW, WORDS>,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> Runnable for WatchedMatrix<D, ROW, COL, WORDS, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let active = self.driver.scan();
            self.debounce(active).await;
            self.wait().await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const POS: KeyPos = KeyPos { row: 1, col: 0 };
    const KEY: KeyIndex<2> = KeyIndex(1);

    #[test]
    fn key_changes_at_the_first_update_after_its_debounce_ran_out() {
        let mut keys = KeyStates::<2, 2, 1>::RELEASED;
        assert_eq!(keys.update(KEY, true), None);
        assert!(matches!(keys.needing_watch().next(), Some((pos, WatchedKey::Pressing(DEBOUNCE_MS))) if pos == POS));
        keys.count_down(DEBOUNCE_MS - 1);
        assert_eq!(keys.update(KEY, true), None);
        keys.count_down(1);
        // The key changes even though the reading went back, and starts to debounce its release.
        assert_eq!(keys.update(KEY, false), Some(true));
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(DEBOUNCE_MS)))));
    }

    #[test]
    fn reading_the_reported_state_again_ends_the_debounce() {
        let mut keys = KeyStates::<2, 2, 1>::RELEASED;
        keys.update(KEY, true);
        keys.count_down(DEBOUNCE_MS);
        keys.update(KEY, true);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
        keys.update(KEY, false);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(_)))));
        assert_eq!(keys.update(KEY, true), None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
        keys.update(KEY, false);
        keys.count_down(DEBOUNCE_MS);
        assert_eq!(keys.update(KEY, false), Some(false));
        assert!(keys.all_released());
    }

    #[test]
    fn key_index_converts_to_and_from_key_pos() {
        assert_eq!(KeyIndex::<2>::from(POS), KEY);
        assert_eq!(KeyPos::from(KeyIndex::<4>(9)), KeyPos { row: 1, col: 2 });
    }

    #[test]
    fn time_left_from_the_watcher_keeps_the_reported_state() {
        let mut keys = KeyStates::<2, 2, 1>::RELEASED;
        keys.update(KEY, true);
        keys.count_down(DEBOUNCE_MS);
        keys.update(KEY, true);
        keys.set_time_left(KEY, Some(5));
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(5)))));
        keys.set_time_left(KEY, None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
    }
}
