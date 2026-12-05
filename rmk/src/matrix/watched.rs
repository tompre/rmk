//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use embassy_time::{Duration, Instant, Timer};

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

const DEBOUNCE_TIME: Duration = Duration::from_millis(DEBOUNCE_THRESHOLD as u64);
const SCAN_INTERVAL: Duration = Duration::from_micros(crate::MATRIX_SCAN_INTERVAL_US as u64);

/// The debounce state of one key.
#[derive(Clone, Copy, Default)]
pub struct KeyState {
    /// Reported pressed.
    pub pressed: bool,
    /// Read active at the last scan.
    pub active: bool,
    /// When the key started to read differently from `pressed`, as in `DefaultDebouncer`. The key
    /// changes once this is `DEBOUNCE_TIME` ago.
    pub changed_at: Option<Instant>,
}

impl KeyState {
    /// A key that is active or reported pressed is debouncing or may start to.
    pub fn needs_watching(&self) -> bool {
        self.active || self.pressed
    }
}

/// The debounce state of every key, indexed `[col][row]`.
pub type KeyGrid<const ROW: usize, const COL: usize> = [[KeyState; ROW]; COL];

/// Drives the matrix pins: scans the keys, sleeps until a key is pressed, and hands held keys to a
/// [`KeyWatcher`] that keeps debouncing them in hardware while the CPU sleeps.
pub trait WatchedMatrixDriver<const ROW: usize, const COL: usize> {
    /// Read whether each key is active into its `active`.
    fn scan(&mut self, keys: &mut KeyGrid<ROW, COL>);

    /// Sleep until any key is pressed.
    async fn wait_for_any_key(&mut self);

    /// Create a key watcher without keys.
    fn key_watcher(&mut self) -> Self::KeyWatcher<'_>;

    type KeyWatcher<'a>: KeyWatcher<ROW, COL>
    where
        Self: 'a;
}

/// Debounces the keys added to it in hardware while the CPU sleeps.
pub trait KeyWatcher<const ROW: usize, const COL: usize> {
    /// Add a key with its debounce state, or return `false` if the hardware can't watch it together with
    /// the keys added so far.
    fn add(&mut self, pos: KeyPos, key: &KeyState) -> bool;

    /// Load the keys' debounce state into the hardware and let it watch them while the CPU sleeps, until a
    /// watched key may have changed or a new key is pressed. Then scan into `keys` and write what the hardware
    /// sampled into their `changed_at`. Dropping the future undoes the wiring.
    async fn watch(self, keys: &mut KeyGrid<ROW, COL>);
}

/// How the matrix waits for the next change.
enum Wait<'a, D, T> {
    /// No key needs watching: sleep in the driver until any key is pressed.
    AnyKey(&'a mut D),
    /// The keys don't fit the driver: scan again after one scan interval.
    Poll,
    /// The key watcher debounces the keys while the CPU sleeps.
    WatchKeys(T),
}

pub struct WatchedMatrix<D, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    driver: D,
    keys: KeyGrid<ROW, COL>,
}

impl<D: WatchedMatrixDriver<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(driver: D) -> Self {
        Self {
            driver,
            keys: [[KeyState::default(); ROW]; COL],
        }
    }

    /// Debounce every key on its new reading like `DefaultDebouncer`: a key changes once it has read
    /// differently from its reported state for `DEBOUNCE_TIME`.
    async fn debounce(&mut self) {
        let now = Instant::now();
        for col in 0..COL {
            for row in 0..ROW {
                let key = &mut self.keys[col][row];
                // The key has read differently from `pressed` since `changed_at`. Once that lasted
                // `DEBOUNCE_TIME`, the key changes, even if this reading went back: the driver may
                // have ended the debounce while the CPU slept, before this reading.
                if key.changed_at.is_some_and(|at| now - at >= DEBOUNCE_TIME) {
                    key.pressed = !key.pressed;
                    key.changed_at = None;
                    let event = KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, key.pressed);
                    publish_event_async(event).await;
                }
                // A reading that differs from the new state starts a new debounce.
                if key.active == key.pressed {
                    key.changed_at = None;
                } else {
                    key.changed_at.get_or_insert(now);
                }
            }
        }
    }

    /// Watch the keys that need watching, or poll if the driver can't take them all.
    fn choose_wait<'w>(driver: &'w mut D, keys: &KeyGrid<ROW, COL>) -> Wait<'w, D, D::KeyWatcher<'w>> {
        if !keys.iter().flatten().any(KeyState::needs_watching) {
            return Wait::AnyKey(driver);
        }
        let mut key_watcher = driver.key_watcher();
        for (col, keys_on_col) in keys.iter().enumerate() {
            for (row, key) in keys_on_col.iter().enumerate() {
                let pos = KeyPos {
                    row: row as u8,
                    col: col as u8,
                };
                if key.needs_watching() && !key_watcher.add(pos, key) {
                    return Wait::Poll;
                }
            }
        }
        Wait::WatchKeys(key_watcher)
    }
}

impl<D: WatchedMatrixDriver<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Runnable for WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            self.driver.scan(&mut self.keys);
            self.debounce().await;
            match Self::choose_wait(&mut self.driver, &self.keys) {
                Wait::AnyKey(driver) => driver.wait_for_any_key().await,
                Wait::Poll => Timer::after(SCAN_INTERVAL).await,
                Wait::WatchKeys(key_watcher) => key_watcher.watch(&mut self.keys).await,
            }
        }
    }
}
