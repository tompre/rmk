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
    assert!(
        DEBOUNCE_THRESHOLD <= u8::MAX as u16,
        "the debounce time must be at most 255 ms"
    );
    DEBOUNCE_THRESHOLD as u8
};

/// A set of keys with one bit per key. Key `(row, col)` is bit `col * ROW + row`. `WORDS` must hold
/// `ROW * COL` bits.
#[derive(Clone, Copy)]
struct KeySet<const ROW: usize, const WORDS: usize>([u32; WORDS]);

impl<const ROW: usize, const WORDS: usize> KeySet<ROW, WORDS> {
    const EMPTY: Self = Self([0; WORDS]);

    fn set(&mut self, pos: KeyPos, contained: bool) {
        let (word, bit) = Self::locate(pos);
        if contained {
            self.0[word] |= bit;
        } else {
            self.0[word] &= !bit;
        }
    }

    fn iter(self) -> impl Iterator<Item = KeyPos> {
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

impl<const ROW: usize, const WORDS: usize> Index<KeyPos> for KeySet<ROW, WORDS> {
    type Output = bool;

    /// Whether the set contains the key. A bit has no address, so the result points to a constant.
    fn index(&self, pos: KeyPos) -> &bool {
        let (word, bit) = Self::locate(pos);
        if self.0[word] & bit != 0 { &true } else { &false }
    }
}

impl<const ROW: usize, const WORDS: usize> BitOr for KeySet<ROW, WORDS> {
    type Output = Self;
    fn bitor(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] | other.0[i]))
    }
}

/// The milliseconds left until each debouncing key changes.
struct Timers<const ROW: usize, const COL: usize>([[u8; ROW]; COL]);

impl<const ROW: usize, const COL: usize> Index<KeyPos> for Timers<ROW, COL> {
    type Output = u8;

    fn index(&self, pos: KeyPos) -> &u8 {
        &self.0[pos.col as usize][pos.row as usize]
    }
}

impl<const ROW: usize, const COL: usize> IndexMut<KeyPos> for Timers<ROW, COL> {
    fn index_mut(&mut self, pos: KeyPos) -> &mut u8 {
        &mut self.0[pos.col as usize][pos.row as usize]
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
        assert!(ROW * COL <= WORDS * u32::BITS as usize, "WORDS must hold one bit per key");
        Self {
            active: KeySet::EMPTY,
            debouncing: KeySet::EMPTY,
            time_left: Timers([[0; ROW]; COL]),
        }
    };

    /// The keys that aren't released: they debounce or are held.
    fn needing_watch(&self) -> impl Iterator<Item = (KeyPos, WatchedKey)> + '_ {
        (self.active | self.debouncing).iter().map(|pos| {
            let time_left = self.time_left[pos];
            let key = match (self.pressed(pos), self.debouncing[pos]) {
                (true, false) => WatchedKey::Held,
                (true, true) => WatchedKey::Releasing(time_left),
                (false, _) => WatchedKey::Pressing(time_left),
            };
            (pos, key)
        })
    }

    /// Debounce the key on a new reading. Returns whether it is pressed now if it changed.
    fn update(&mut self, pos: KeyPos, active: bool) -> Option<bool> {
        let time_left = &mut self.time_left[pos];
        let debouncing = self.debouncing[pos];
        // A debounce ends once its time runs out, even if this reading went back: the key watcher may have
        // ended it while the CPU slept, before this reading.
        let changed = debouncing && *time_left == 0;
        let pressed = (self.active[pos] != debouncing) != changed;
        // A reading that differs from the reported state starts a debounce, unless one runs already; one
        // that matches ends it.
        if active != pressed && (!debouncing || changed) {
            *time_left = DEBOUNCE_MS;
        }
        self.active.set(pos, active);
        self.debouncing.set(pos, active != pressed);
        changed.then_some(pressed)
    }

    /// Count every debounce down by `ms`, stopping at zero.
    fn count_down(&mut self, ms: u8) {
        for pos in self.debouncing.iter() {
            self.time_left[pos] = self.time_left[pos].saturating_sub(ms);
        }
    }

    /// Take what the key watcher sampled for a key: `None` if it reads its reported state, or the
    /// milliseconds left until it changes. A debounce that ran out changes the key at the next update.
    fn set_time_left(&mut self, pos: KeyPos, time_left: Option<u8>) {
        let pressed = self.pressed(pos);
        self.debouncing.set(pos, time_left.is_some());
        self.active.set(pos, pressed != time_left.is_some());
        if let Some(ms) = time_left {
            self.time_left[pos] = ms;
        }
    }

    fn pressed(&self, pos: KeyPos) -> bool {
        self.active[pos] != self.debouncing[pos]
    }

    fn positions() -> impl Iterator<Item = KeyPos> {
        (0..COL).flat_map(|col| {
            (0..ROW).map(move |row| KeyPos {
                row: row as u8,
                col: col as u8,
            })
        })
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
pub trait WatchedMatrixDriver<const ROW: usize, const COL: usize> {
    /// Read whether each key is active, indexed `[col][row]`.
    fn scan(&mut self) -> [[bool; ROW]; COL];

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
    D: WatchedMatrixDriver<ROW, COL>,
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
    async fn debounce(&mut self, key_active: [[bool; ROW]; COL]) {
        for pos in KeyStates::<ROW, COL, WORDS>::positions() {
            if let Some(pressed) = self.keys.update(pos, key_active[pos.col as usize][pos.row as usize]) {
                let (row, col) = (pos.row as usize + ROW_OFFSET, pos.col as usize + COL_OFFSET);
                publish_event_async(KeyboardEvent::key(row as u8, col as u8, pressed)).await;
            }
        }
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if self.keys.needing_watch().next().is_none() {
            return self.driver.wait_for_any_key().await;
        }
        let added = (self.keys.needing_watch()).try_fold(self.driver.key_watcher(), |watcher, (pos, key)| {
            watcher.add(pos, key)
        });
        let Ok(key_watcher) = added else {
            // The time left counts whole milliseconds. Counting the least time slept only delays a
            // debounce, it never ends one early.
            Timer::after_millis(1).await;
            return self.keys.count_down(1);
        };
        for (pos, time_left) in key_watcher.watch().await {
            self.keys.set_time_left(pos, time_left);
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

    const POS: KeyPos = KeyPos { row: 1, col: 0 };

    #[test]
    fn key_changes_at_the_first_update_after_its_debounce_ran_out() {
        let mut keys = KeyStates::<2, 2, 1>::RELEASED;
        assert_eq!(keys.update(POS, true), None);
        assert!(matches!(keys.needing_watch().next(), Some((pos, WatchedKey::Pressing(DEBOUNCE_MS))) if pos == POS));
        keys.count_down(DEBOUNCE_MS - 1);
        assert_eq!(keys.update(POS, true), None);
        keys.count_down(1);
        // The key changes even though the reading went back, and starts to debounce its release.
        assert_eq!(keys.update(POS, false), Some(true));
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(DEBOUNCE_MS)))));
    }

    #[test]
    fn reading_the_reported_state_again_ends_the_debounce() {
        let mut keys = KeyStates::<2, 2, 1>::RELEASED;
        keys.update(POS, true);
        keys.count_down(DEBOUNCE_MS);
        keys.update(POS, true);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
        keys.update(POS, false);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(_)))));
        assert_eq!(keys.update(POS, true), None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
        keys.update(POS, false);
        keys.count_down(DEBOUNCE_MS);
        assert_eq!(keys.update(POS, false), Some(false));
        assert!(keys.needing_watch().next().is_none());
    }

    #[test]
    fn time_left_from_the_watcher_keeps_the_reported_state() {
        let mut keys = KeyStates::<2, 2, 1>::RELEASED;
        keys.update(POS, true);
        keys.count_down(DEBOUNCE_MS);
        keys.update(POS, true);
        keys.set_time_left(POS, Some(5));
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(5)))));
        keys.set_time_left(POS, None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
    }
}
