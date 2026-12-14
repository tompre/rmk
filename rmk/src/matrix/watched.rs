//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use embassy_time::Timer;
use rmk_types::key_position::KeyPos;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// Test build: what the matrix did since boot, indexed by the constants in [`stat`].
pub static STATS: [core::sync::atomic::AtomicU32; stat::COUNT] =
    [const { core::sync::atomic::AtomicU32::new(0) }; stat::COUNT];

/// Indices into [`STATS`] and their names, for a stats dump.
pub mod stat {
    /// Matrix loop passes: each one is a CPU wake for the matrix.
    pub const PASSES: usize = 0;
    /// Milliseconds slept polling, because the hardware couldn't watch the keys.
    pub const POLL_MS: usize = 1;
    /// Watches with no key, waiting for any press.
    pub const WATCH_IDLE: usize = 2;
    /// Watches of one key, which RTC2 counts.
    pub const WATCH_SINGLE: usize = 3;
    /// Watches of several keys on one output pin.
    pub const WATCH_COLUMN: usize = 4;
    /// Watches of keys on several output pins.
    pub const WATCH_COLUMNS: usize = 5;
    /// Milliseconds slept in each kind of watch with keys.
    pub const MS_SINGLE: usize = 6;
    pub const MS_COLUMN: usize = 7;
    pub const MS_COLUMNS: usize = 8;
    /// Watches refused, by the resource that ran out.
    pub const FULL_KEYS: usize = 9;
    pub const FULL_TIMERS: usize = 10;
    pub const FULL_COLUMNS: usize = 11;
    pub const FULL_GPIOTE: usize = 12;
    pub const FULL_PPI: usize = 13;
    /// Why a watch with keys woke: the hardware (a counter, RTC2 or the EGU), an unwatched press, or a press
    /// debounce ending.
    pub const WAKE_HW: usize = 14;
    pub const WAKE_PRESS: usize = 15;
    pub const WAKE_DEADLINE: usize = 16;
    pub const COUNT: usize = 17;
    pub const NAMES: [&str; COUNT] = [
        "passes", "poll_ms", "w_idle", "w_1key", "w_col", "w_cols", "ms_1key", "ms_col", "ms_cols", "f_keys",
        "f_timer", "f_cols", "f_gpiote", "f_ppi", "wk_hw", "wk_press", "wk_dline",
    ];
}

/// Test build: add `n` to the count at index `i` of [`STATS`].
pub(crate) fn count(i: usize, n: u32) {
    STATS[i].fetch_add(n, core::sync::atomic::Ordering::Relaxed);
}

/// The debounce time in milliseconds. A byte is enough: a debounce near 255 ms would already add far too
/// much latency.
const DEBOUNCE_MS: u8 = {
    core::assert!(
        DEBOUNCE_THRESHOLD <= u8::MAX as u16,
        "the debounce time must be at most 255 ms"
    );
    DEBOUNCE_THRESHOLD as u8
};

/// The debounce state of every key, as in `DefaultDebouncer`, by `[col][row]`. `None` is a released key that reads
/// released. Every other key needs watching, so its state is the [`WatchedKey`] the driver watches.
pub struct KeyStates<const ROW: usize, const COL: usize>([[Option<WatchedKey>; ROW]; COL]);

impl<const ROW: usize, const COL: usize> KeyStates<ROW, COL> {
    const RELEASED: Self = {
        core::assert!(ROW * COL <= u8::MAX as usize + 1, "a matrix can have at most 256 keys");
        Self([[None; ROW]; COL])
    };

    /// The keys that aren't released: they debounce or are held.
    pub fn needing_watch(&self) -> impl Iterator<Item = (KeyPos, WatchedKey)> + '_ {
        self.0.as_flattened().iter().enumerate().filter_map(|(index, key)| {
            let pos = KeyPos {
                row: (index % ROW) as u8,
                col: (index / ROW) as u8,
            };
            Some((pos, (*key)?))
        })
    }

    /// Count every debounce down by `ms`, stopping at zero.
    fn count_down(&mut self, ms: u8) {
        for key in self.0.as_flattened_mut() {
            if let Some(WatchedKey::Pressing(left) | WatchedKey::Releasing(left)) = key {
                *left = left.saturating_sub(ms);
            }
        }
    }

    /// Take what the driver sampled for a key: `None` if it reads its reported state, or the
    /// milliseconds left until it changes. A debounce that ran out changes the key at the next update.
    pub fn set_time_left(&mut self, pos: KeyPos, time_left: Option<u8>) {
        let key = &mut self.0[pos.col as usize][pos.row as usize];
        let pressed = key.is_some_and(WatchedKey::pressed);
        *key = match time_left {
            None => pressed.then_some(WatchedKey::Held),
            Some(ms) if pressed => Some(WatchedKey::Releasing(ms)),
            Some(ms) => Some(WatchedKey::Pressing(ms)),
        };
    }
}

/// A key the driver watches: held, or debouncing with the milliseconds left until it changes.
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

    /// Debounce a key on a new reading, `None` being a released key that reads released. Returns whether it is
    /// pressed now if it changed.
    fn update(key: &mut Option<Self>, active: bool) -> Option<bool> {
        // A debounce ends once its time runs out, even if this reading went back: the driver may have ended it
        // while the CPU slept, before this reading.
        let (pressed, changed) = match *key {
            Some(Self::Pressing(0)) => (true, true),
            Some(Self::Releasing(0)) => (false, true),
            other => (other.is_some_and(Self::pressed), false),
        };
        // A reading that differs from the reported state starts a debounce, unless one runs already; one that
        // matches ends it.
        *key = match *key {
            Some(debouncing @ (Self::Pressing(_) | Self::Releasing(_))) if !changed && active != pressed => {
                Some(debouncing)
            }
            _ if active == pressed => pressed.then_some(Self::Held),
            _ if pressed => Some(Self::Releasing(DEBOUNCE_MS)),
            _ => Some(Self::Pressing(DEBOUNCE_MS)),
        };
        changed.then_some(pressed)
    }
}

/// The hardware can't watch all the keys together.
#[derive(Debug)]
pub struct WatcherFull;

/// Drives the matrix pins: scans the keys and sleeps until one may have changed, while the hardware keeps
/// debouncing the held keys.
pub trait WatchedMatrixDriver<const ROW: usize, const COL: usize> {
    /// Read which keys are active, by `[col][row]`.
    fn scan(&mut self) -> [[bool; ROW]; COL];

    /// Sleep until any key is pressed, or until a key [`KeyStates::needing_watch`] may have changed while the
    /// hardware watched it. Then [`KeyStates::set_time_left`] for each watched key: the matrix alone changes the
    /// reported state. Fails before it sleeps if the hardware can't watch the keys together, which depends only on
    /// which keys need watching.
    async fn watch(&mut self, keys: &mut KeyStates<ROW, COL>) -> Result<(), WatcherFull>;
}

pub struct WatchedMatrix<
    D,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize = 0,
    const COL_OFFSET: usize = 0,
> {
    driver: D,
    keys: KeyStates<ROW, COL>,
    /// Which keys needed watching, by `[col][row]`, when the driver last couldn't watch them together. The matrix
    /// polls without asking the driver again until that changes, since every attempt would fail the same way.
    unwatchable: Option<[[bool; ROW]; COL]>,
}

impl<
    D: WatchedMatrixDriver<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(driver: D) -> Self {
        Self {
            driver,
            keys: KeyStates::RELEASED,
            unwatchable: None,
        }
    }
}

impl<
    D: WatchedMatrixDriver<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> Runnable for WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            count(stat::PASSES, 1);
            // Debounce every key on its new reading and report the keys that changed.
            let active = self.driver.scan();
            for col in 0..COL {
                for row in 0..ROW {
                    if let Some(pressed) = WatchedKey::update(&mut self.keys.0[col][row], active[col][row]) {
                        let (row, col) = (row + ROW_OFFSET, col + COL_OFFSET);
                        publish_event_async(KeyboardEvent::key(row as u8, col as u8, pressed)).await;
                    }
                }
            }
            let needing_watch = self.keys.0.map(|col| col.map(|key| key.is_some()));
            if self.unwatchable != Some(needing_watch) {
                match self.driver.watch(&mut self.keys).await {
                    Ok(()) => {
                        self.unwatchable = None;
                        continue;
                    }
                    Err(WatcherFull) => self.unwatchable = Some(needing_watch),
                }
            }
            // Poll the keys the hardware can't watch. The time left counts whole milliseconds. Counting the
            // least time slept only delays a debounce, it never ends one early.
            Timer::after_millis(1).await;
            count(stat::POLL_MS, 1);
            self.keys.count_down(1);
        }
    }
}

#[cfg(test)]
mod tests {
    use embassy_futures::select::select;

    use super::*;
    use crate::test_support::test_block_on;

    const POS: KeyPos = KeyPos { row: 1, col: 0 };

    fn update(keys: &mut KeyStates<2, 2>, active: bool) -> Option<bool> {
        WatchedKey::update(&mut keys.0[POS.col as usize][POS.row as usize], active)
    }

    #[test]
    fn key_changes_at_the_first_update_after_its_debounce_ran_out() {
        let mut keys = KeyStates::<2, 2>::RELEASED;
        assert_eq!(update(&mut keys, true), None);
        assert!(matches!(keys.needing_watch().next(), Some((pos, WatchedKey::Pressing(DEBOUNCE_MS))) if pos == POS));
        keys.count_down(DEBOUNCE_MS - 1);
        assert_eq!(update(&mut keys, true), None);
        keys.count_down(1);
        // The key changes even though the reading went back, and starts to debounce its release.
        assert_eq!(update(&mut keys, false), Some(true));
        assert!(matches!(
            keys.needing_watch().next(),
            Some((_, WatchedKey::Releasing(DEBOUNCE_MS)))
        ));
    }

    #[test]
    fn reading_the_reported_state_again_ends_the_debounce() {
        let mut keys = KeyStates::<2, 2>::RELEASED;
        update(&mut keys, true);
        keys.count_down(DEBOUNCE_MS);
        update(&mut keys, true);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
        update(&mut keys, false);
        assert!(matches!(
            keys.needing_watch().next(),
            Some((_, WatchedKey::Releasing(_)))
        ));
        assert_eq!(update(&mut keys, true), None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
        update(&mut keys, false);
        keys.count_down(DEBOUNCE_MS);
        assert_eq!(update(&mut keys, false), Some(false));
        assert!(keys.needing_watch().next().is_none());
    }

    #[test]
    fn needing_watch_reports_the_position_of_each_key() {
        let mut keys = KeyStates::<4, 3>::RELEASED;
        keys.0[2][1] = Some(WatchedKey::Held);
        assert!(matches!(
            keys.needing_watch().next(),
            Some((KeyPos { row: 1, col: 2 }, WatchedKey::Held))
        ));
    }

    #[test]
    fn time_left_from_the_watcher_keeps_the_reported_state() {
        let mut keys = KeyStates::<2, 2>::RELEASED;
        update(&mut keys, true);
        keys.count_down(DEBOUNCE_MS);
        update(&mut keys, true);
        keys.set_time_left(POS, Some(5));
        assert!(matches!(
            keys.needing_watch().next(),
            Some((_, WatchedKey::Releasing(5)))
        ));
        keys.set_time_left(POS, None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
    }

    /// Fails every watch, like a driver whose hardware can't watch the held keys together.
    struct Unwatchable {
        watches: usize,
    }

    impl WatchedMatrixDriver<2, 2> for Unwatchable {
        fn scan(&mut self) -> [[bool; 2]; 2] {
            [[true, true], [false, false]]
        }

        async fn watch(&mut self, _keys: &mut KeyStates<2, 2>) -> Result<(), WatcherFull> {
            self.watches += 1;
            Err(WatcherFull)
        }
    }

    #[test]
    fn polling_asks_the_driver_again_only_once_other_keys_need_watching() {
        let mut matrix = WatchedMatrix::<_, 2, 2>::new(Unwatchable { watches: 0 });
        // Both keys press and debounce while the matrix polls, but the same two keys need watching throughout.
        test_block_on(select(matrix.run(), Timer::after_millis(50)));
        assert_eq!(matrix.driver.watches, 1);
    }
}
