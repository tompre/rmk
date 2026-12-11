//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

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

/// The debounce state of every key, as in `DefaultDebouncer`, by `[col][row]`. `None` is a released key that reads
/// released. Every other key needs watching, so its state is the [`WatchedKey`] the key watcher gets.
struct KeyStates<const ROW: usize, const COL: usize>([[Option<WatchedKey>; ROW]; COL]);

impl<const ROW: usize, const COL: usize> KeyStates<ROW, COL> {
    const RELEASED: Self = {
        core::assert!(ROW * COL <= u8::MAX as usize + 1, "a matrix can have at most 256 keys");
        Self([[None; ROW]; COL])
    };

    fn all_released(&self) -> bool {
        self.0.as_flattened().iter().all(Option::is_none)
    }

    /// The keys that aren't released: they debounce or are held.
    fn needing_watch(&self) -> impl Iterator<Item = (KeyPos, WatchedKey)> + '_ {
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

    /// Take what the key watcher sampled for a key: `None` if it reads its reported state, or the
    /// milliseconds left until it changes. A debounce that ran out changes the key at the next update.
    fn set_time_left(&mut self, pos: KeyPos, time_left: Option<u8>) {
        let key = &mut self.0[pos.col as usize][pos.row as usize];
        let pressed = key.is_some_and(WatchedKey::pressed);
        *key = match time_left {
            None => pressed.then_some(WatchedKey::Held),
            Some(ms) if pressed => Some(WatchedKey::Releasing(ms)),
            Some(ms) => Some(WatchedKey::Pressing(ms)),
        };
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

    /// Debounce a key on a new reading, `None` being a released key that reads released. Returns whether it is
    /// pressed now if it changed.
    fn update(key: &mut Option<Self>, active: bool) -> Option<bool> {
        // A debounce ends once its time runs out, even if this reading went back: the key watcher may have ended it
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

/// Drives the matrix pins: scans the keys, sleeps until a key is pressed, and hands held keys to a
/// [`KeyWatcher`] that keeps debouncing them in hardware while the CPU sleeps.
pub trait WatchedMatrixDriver<const ROW: usize, const COL: usize> {
    /// Read which keys are active, by `[col][row]`.
    fn scan(&mut self) -> [[bool; ROW]; COL];

    /// Sleep until any key is pressed.
    async fn wait_for_any_key(&mut self);

    /// Set up a key watcher for the keys, unless the hardware can't watch them all together.
    fn key_watcher(
        &mut self,
        keys: impl IntoIterator<Item = (KeyPos, WatchedKey)>,
    ) -> Result<Self::KeyWatcher<'_>, WatcherFull>;

    type KeyWatcher<'a>: KeyWatcher
    where
        Self: 'a;
}

/// Debounces its keys in hardware while the CPU sleeps.
pub trait KeyWatcher {
    /// Let the hardware watch the keys while the CPU sleeps, until a watched key may have changed or a new
    /// key is pressed. Then pass `sampled` each key with `None` if it reads its reported state, or the
    /// milliseconds left until it changes: the matrix alone changes the reported state. Dropping the future
    /// undoes the wiring.
    async fn watch(self, sampled: impl FnMut(KeyPos, Option<u8>));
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
        }
    }

    /// Debounce every key on its new reading and report the keys that changed.
    async fn debounce(&mut self, active: [[bool; ROW]; COL]) {
        for col in 0..COL {
            for row in 0..ROW {
                if let Some(pressed) = WatchedKey::update(&mut self.keys.0[col][row], active[col][row]) {
                    let (row, col) = (row + ROW_OFFSET, col + COL_OFFSET);
                    publish_event_async(KeyboardEvent::key(row as u8, col as u8, pressed)).await;
                }
            }
        }
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if self.keys.all_released() {
            return self.driver.wait_for_any_key().await;
        }
        let Ok(key_watcher) = self.driver.key_watcher(self.keys.needing_watch()) else {
            // The time left counts whole milliseconds. Counting the least time slept only delays a
            // debounce, it never ends one early.
            Timer::after_millis(1).await;
            return self.keys.count_down(1);
        };
        key_watcher
            .watch(|pos, time_left| self.keys.set_time_left(pos, time_left))
            .await;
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
        assert!(keys.all_released());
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
}
