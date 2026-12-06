//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use embassy_time::Timer;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// The debounce time in milliseconds. It has to fit the 6 bits of [`KeyState`]: a debounce near 63 ms
/// would already add far too much latency.
const DEBOUNCE_MS: u8 = {
    assert!(
        DEBOUNCE_THRESHOLD <= KeyState::TIME_LEFT as u16,
        "the debounce time must be at most 63 ms"
    );
    DEBOUNCE_THRESHOLD as u8
};

/// The debounce state of one key in a byte: whether it read pressed at the last scan, whether that
/// differs from its reported state, and the milliseconds left until it changes to the state it reads, as
/// in `DefaultDebouncer`. The reported state follows from the first two.
#[derive(Clone, Copy)]
struct KeyState(u8);

impl KeyState {
    const ACTIVE: u8 = 1 << 7;
    const DEBOUNCING: u8 = 1 << 6;
    const TIME_LEFT: u8 = (1 << 6) - 1;

    const RELEASED: Self = Self(0);

    fn active(self) -> bool {
        self.0 & Self::ACTIVE != 0
    }

    fn debouncing(self) -> bool {
        self.0 & Self::DEBOUNCING != 0
    }

    fn pressed(self) -> bool {
        self.active() != self.debouncing()
    }

    fn time_left(self) -> Option<u8> {
        self.debouncing().then_some(self.0 & Self::TIME_LEFT)
    }

    /// Keep the reported state, and read it again (`None`) or read differently with `time_left` ms left.
    fn with_time_left(self, time_left: Option<u8>) -> Self {
        let pressed = if self.pressed() { Self::ACTIVE } else { 0 };
        match time_left {
            None => Self(pressed),
            Some(ms) => Self((pressed ^ Self::ACTIVE) | Self::DEBOUNCING | ms.min(DEBOUNCE_MS)),
        }
    }

    /// Report the state the key reads.
    fn change(self) -> Self {
        Self(self.0 & Self::ACTIVE)
    }

    /// Take a new reading: one that differs from the reported state starts a debounce, unless one runs
    /// already; one that matches ends it.
    fn read(self, active: bool) -> Self {
        match (active == self.pressed(), self.time_left()) {
            (true, _) => self.with_time_left(None),
            (false, Some(_)) => self,
            (false, None) => self.with_time_left(Some(DEBOUNCE_MS)),
        }
    }
}

/// The debounce state of every key, indexed `[col][row]`.
struct KeyStates<const ROW: usize, const COL: usize>([[KeyState; ROW]; COL]);

impl<const ROW: usize, const COL: usize> KeyStates<ROW, COL> {
    /// A key that isn't released is debouncing or held.
    fn any_needs_watching(&self) -> bool {
        self.0.iter().flatten().any(|key| key.active() || key.debouncing())
    }

    fn needing_watch(&self) -> impl Iterator<Item = (KeyPos, WatchedKey)> + '_ {
        self.iter().filter_map(|(pos, key)| {
            let watched = match (key.pressed(), key.time_left()) {
                (false, None) => return None,
                (false, Some(ms)) => WatchedKey::Pressing(ms),
                (true, None) => WatchedKey::Held,
                (true, Some(ms)) => WatchedKey::Releasing(ms),
            };
            Some((pos, watched))
        })
    }

    /// Change the keys whose debounce ended, even if the last reading went back: the key watcher may have
    /// ended it while the CPU slept, before that reading. Yields each changed key and whether it is now
    /// pressed.
    fn finish_debounces(&mut self) -> impl Iterator<Item = (KeyPos, bool)> + '_ {
        self.iter_mut().filter_map(|(pos, key)| {
            (key.time_left() == Some(0)).then(|| {
                *key = key.change();
                (pos, key.pressed())
            })
        })
    }

    fn read(&mut self, key_active: [[bool; ROW]; COL]) {
        for (pos, key) in self.iter_mut() {
            *key = key.read(key_active[pos.col as usize][pos.row as usize]);
        }
    }

    /// Count every debounce down by `ms`, stopping at zero.
    fn count_down(&mut self, ms: u8) {
        for key in self.0.iter_mut().flatten() {
            *key = key.with_time_left(key.time_left().map(|left| left.saturating_sub(ms)));
        }
    }

    /// Take what the key watcher sampled for a key: `None` if it reads its reported state, or the
    /// milliseconds left until it changes.
    fn update(&mut self, pos: KeyPos, time_left: Option<u8>) {
        let key = &mut self.0[pos.col as usize][pos.row as usize];
        *key = key.with_time_left(time_left);
    }

    fn iter(&self) -> impl Iterator<Item = (KeyPos, KeyState)> + '_ {
        self.0.iter().enumerate().flat_map(|(col, keys)| {
            keys.iter().enumerate().map(move |(row, key)| (Self::pos(row, col), *key))
        })
    }

    fn iter_mut(&mut self) -> impl Iterator<Item = (KeyPos, &mut KeyState)> + '_ {
        self.0.iter_mut().enumerate().flat_map(|(col, keys)| {
            keys.iter_mut().enumerate().map(move |(row, key)| (Self::pos(row, col), key))
        })
    }

    fn pos(row: usize, col: usize) -> KeyPos {
        KeyPos {
            row: row as u8,
            col: col as u8,
        }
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

pub struct WatchedMatrix<D, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    driver: D,
    keys: KeyStates<ROW, COL>,
}

impl<D: WatchedMatrixDriver<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(driver: D) -> Self {
        Self {
            driver,
            keys: KeyStates([[KeyState::RELEASED; ROW]; COL]),
        }
    }

    /// Report the keys whose debounce ended, then debounce every key on its new reading.
    async fn debounce(&mut self, key_active: [[bool; ROW]; COL]) {
        for (pos, pressed) in self.keys.finish_debounces() {
            let (row, col) = (pos.row as usize + ROW_OFFSET, pos.col as usize + COL_OFFSET);
            publish_event_async(KeyboardEvent::key(row as u8, col as u8, pressed)).await;
        }
        self.keys.read(key_active);
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if !self.keys.any_needs_watching() {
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
            self.keys.update(pos, time_left);
        }
    }
}

impl<D: WatchedMatrixDriver<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Runnable for WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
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

    #[test]
    fn press_debounces_and_changes_once_its_time_runs_out() {
        let key = KeyState::RELEASED.read(true);
        assert!(!key.pressed() && key.active());
        assert_eq!(key.time_left(), Some(DEBOUNCE_MS));
        let key = key.with_time_left(Some(1)).read(true);
        assert_eq!(key.time_left(), Some(1));
        let key = key.change();
        assert!(key.pressed() && key.active());
        assert_eq!(key.time_left(), None);
    }

    #[test]
    fn reading_the_reported_state_again_ends_the_debounce() {
        let releasing = KeyState::RELEASED.read(true).change().read(false);
        assert!(releasing.pressed() && !releasing.active());
        let key = releasing.read(true);
        assert!(key.pressed() && key.active());
        assert_eq!(key.time_left(), None);
    }

    #[test]
    fn keys_finish_their_debounce_after_counting_down() {
        let mut keys = KeyStates::<2, 2>([[KeyState::RELEASED; 2]; 2]);
        keys.read([[false, true], [false, false]]);
        let pressing = KeyPos { row: 1, col: 0 };
        assert!(matches!(keys.needing_watch().next(), Some((pos, WatchedKey::Pressing(_))) if pos == pressing));
        keys.count_down(DEBOUNCE_MS - 1);
        assert_eq!(keys.finish_debounces().count(), 0);
        keys.count_down(1);
        assert!(keys.finish_debounces().eq([(pressing, true)]));
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
    }

    #[test]
    fn time_left_from_the_watcher_keeps_the_reported_state() {
        let mut keys = KeyStates::<1, 1>([[KeyState::RELEASED.read(true).change(); 1]; 1]);
        let pos = KeyPos { row: 0, col: 0 };
        keys.update(pos, Some(5));
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Releasing(5)))));
        keys.update(pos, None);
        assert!(matches!(keys.needing_watch().next(), Some((_, WatchedKey::Held))));
    }
}
