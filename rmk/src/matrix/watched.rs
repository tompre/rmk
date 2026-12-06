//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use embassy_time::Timer;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// The debounce time in milliseconds. It has to fit the 6 bits of [`WatchedKeyState`]: a debounce near
/// 63 ms would already add far too much latency.
const DEBOUNCE_MS: u8 = {
    assert!(
        DEBOUNCE_THRESHOLD <= WatchedKeyState::TIME_LEFT as u16,
        "the debounce time must be at most 63 ms"
    );
    DEBOUNCE_THRESHOLD as u8
};

/// The debounce state of one key in a byte: whether it read pressed at the last scan, whether that
/// differs from its reported state, and the milliseconds left until it changes to the state it reads, as
/// in `DefaultDebouncer`. The reported state follows from the first two.
#[derive(Clone, Copy)]
pub struct WatchedKeyState(u8);

impl WatchedKeyState {
    const ACTIVE: u8 = 1 << 7;
    const DEBOUNCING: u8 = 1 << 6;
    const TIME_LEFT: u8 = (1 << 6) - 1;

    pub const RELEASED: Self = Self(0);

    /// Read pressed at the last scan.
    pub fn active(self) -> bool {
        self.0 & Self::ACTIVE != 0
    }

    /// Reported pressed.
    pub fn pressed(self) -> bool {
        self.active() != self.debouncing()
    }

    /// The milliseconds left until the key changes, if it reads differently from its reported state.
    pub fn time_left(self) -> Option<u8> {
        self.debouncing().then_some(self.0 & Self::TIME_LEFT)
    }

    /// A key that isn't released is debouncing or held.
    pub fn needs_watching(self) -> bool {
        self.0 & (Self::ACTIVE | Self::DEBOUNCING) != 0
    }

    /// Keep the reported state, and read it again (`None`) or read differently with `time_left` ms left.
    pub fn with_time_left(self, time_left: Option<u8>) -> Self {
        let pressed = if self.pressed() { Self::ACTIVE } else { 0 };
        match time_left {
            None => Self(pressed),
            Some(ms) => Self((pressed ^ Self::ACTIVE) | Self::DEBOUNCING | ms.min(DEBOUNCE_MS)),
        }
    }

    /// Count the time left down by `ms`, stopping at zero.
    pub fn count_down(self, ms: u8) -> Self {
        self.with_time_left(self.time_left().map(|left| left.saturating_sub(ms)))
    }

    fn debouncing(self) -> bool {
        self.0 & Self::DEBOUNCING != 0
    }

    /// Report the state the key reads.
    fn change(self) -> Self {
        Self(self.0 & Self::ACTIVE)
    }

    /// Take a new reading: one that differs from the reported state starts a debounce, unless one runs
    /// already; one that matches ends it.
    fn read(self, active: bool) -> Self {
        match (active == self.pressed(), self.debouncing()) {
            (true, _) => self.with_time_left(None),
            (false, true) => self,
            (false, false) => self.with_time_left(Some(DEBOUNCE_MS)),
        }
    }
}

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
pub trait KeyWatcher {
    /// Add a key with its debounce state, or return `false` if the hardware can't watch it together with
    /// the keys added so far.
    fn add(&mut self, pos: KeyPos, key: WatchedKeyState) -> bool;

    /// Load the keys' debounce state into the hardware and let it watch them while the CPU sleeps, until a
    /// watched key may have changed or a new key is pressed. Then return each added key with what the
    /// hardware sampled, as [`WatchedKeyState::with_time_left`] or [`WatchedKeyState::count_down`] set it:
    /// the matrix alone changes the reported state. Dropping the future undoes the wiring.
    async fn watch(self) -> impl IntoIterator<Item = (KeyPos, WatchedKeyState)>;
}

pub struct WatchedMatrix<D, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    driver: D,
    /// The debounce state of every key, indexed `[col][row]`.
    keys: [[WatchedKeyState; ROW]; COL],
}

impl<D: WatchedMatrixDriver<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(driver: D) -> Self {
        Self {
            driver,
            keys: [[WatchedKeyState::RELEASED; ROW]; COL],
        }
    }

    /// Debounce every key on its new reading and report the keys that changed.
    async fn debounce(&mut self, key_active: [[bool; ROW]; COL]) {
        for (col, (keys, levels)) in self.keys.iter_mut().zip(key_active).enumerate() {
            for (row, (key, active)) in keys.iter_mut().zip(levels).enumerate() {
                // A debounce ends once its time runs out, even if this reading went back: the key watcher
                // may have ended it while the CPU slept, before this reading.
                if key.time_left() == Some(0) {
                    *key = key.change();
                    let event = KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, key.pressed());
                    publish_event_async(event).await;
                }
                *key = key.read(active);
            }
        }
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if !self.keys.iter().flatten().any(|key| key.needs_watching()) {
            return self.driver.wait_for_any_key().await;
        }
        let mut key_watcher = self.driver.key_watcher();
        let all_added = 'add: {
            for (col, keys) in self.keys.iter().enumerate() {
                for (row, key) in keys.iter().enumerate() {
                    let pos = KeyPos {
                        row: row as u8,
                        col: col as u8,
                    };
                    if key.needs_watching() && !key_watcher.add(pos, *key) {
                        break 'add false;
                    }
                }
            }
            true
        };
        if !all_added {
            // The time left counts whole milliseconds. Counting the least time slept only delays a
            // debounce, it never ends one early.
            Timer::after_millis(1).await;
            for key in self.keys.iter_mut().flatten() {
                *key = key.count_down(1);
            }
            return;
        }
        for (pos, key) in key_watcher.watch().await {
            self.keys[pos.col as usize][pos.row as usize] = key;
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
        let key = WatchedKeyState::RELEASED.read(true);
        assert!(!key.pressed() && key.active());
        assert_eq!(key.time_left(), Some(DEBOUNCE_MS));
        let key = key.count_down(DEBOUNCE_MS - 1).read(true);
        assert_eq!(key.time_left(), Some(1));
        let key = key.count_down(1);
        assert_eq!(key.time_left(), Some(0));
        let key = key.change();
        assert!(key.pressed() && key.active());
        assert_eq!(key.time_left(), None);
    }

    #[test]
    fn reading_the_reported_state_again_ends_the_debounce() {
        let pressed = WatchedKeyState::RELEASED.read(true).change();
        let releasing = pressed.read(false);
        assert!(releasing.pressed() && !releasing.active());
        let key = releasing.read(true);
        assert!(key.pressed() && key.active());
        assert_eq!(key.time_left(), None);
    }

    #[test]
    fn time_left_from_the_watcher_keeps_the_reported_state() {
        let pressed = WatchedKeyState::RELEASED.read(true).change();
        let releasing = pressed.with_time_left(Some(5));
        assert!(releasing.pressed() && !releasing.active());
        assert_eq!(releasing.time_left(), Some(5));
        assert!(releasing.with_time_left(None).active());
        assert_eq!(releasing.count_down(u8::MAX).time_left(), Some(0));
    }
}
