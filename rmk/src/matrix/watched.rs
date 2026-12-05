//! A matrix that keeps the debounce state in RAM and hands it to a [`KeyWatcher`] while the CPU sleeps.
//! The watcher samples the held keys in hardware and wakes the CPU only when a key may have changed,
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
pub struct KeyDebounce {
    /// Reported pressed.
    pub pressed: bool,
    /// Read active at the last scan.
    pub active: bool,
    /// When the key started to read differently from `pressed`, as in `DefaultDebouncer`. The key
    /// changes once this is `DEBOUNCE_TIME` ago.
    pub changed_at: Option<Instant>,
}

impl KeyDebounce {
    /// A key that is active or reported pressed is debouncing or may start to.
    pub fn needs_watching(&self) -> bool {
        self.active || self.pressed
    }
}

/// The debounce state of every key, indexed `[col][row]`.
pub type KeyGrid<const ROW: usize, const COL: usize> = [[KeyDebounce; ROW]; COL];

/// Hardware that keeps debouncing held keys while the CPU sleeps.
pub trait KeyWatcher<const ROW: usize, const COL: usize> {
    /// Read whether each key is active into its `active`.
    fn scan(&mut self, keys: &mut KeyGrid<ROW, COL>);

    /// Sleep until any key is pressed.
    async fn wait_for_any_key(&mut self);

    /// Load the debounce state of every key that needs watching into the hardware and wire it to watch
    /// them, or return `None` if the hardware can't watch them all at once. Dropping the watch undoes
    /// the wiring.
    fn get_watch<'a>(&'a mut self, keys: &'a mut KeyGrid<ROW, COL>) -> Option<Self::Watch<'a>>;

    type Watch<'a>: Watch
    where
        Self: 'a;
}

/// Keys wired into the hardware.
pub trait Watch {
    /// Sleep until a watched key may have changed or a new key is pressed. Then write what the hardware
    /// sampled into the keys' `changed_at`.
    async fn wait(self);
}

/// How the matrix waits for the next change.
enum Wait<'a, W, T> {
    /// No key needs watching: sleep in the watcher until any key is pressed.
    AnyKey(&'a mut W),
    /// The keys don't fit the watcher: scan again after one scan interval.
    Poll,
    /// The watcher debounces the keys while the CPU sleeps.
    Watch(T),
}

pub struct WatchedMatrix<W, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    watcher: W,
    keys: KeyGrid<ROW, COL>,
}

impl<W: KeyWatcher<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    WatchedMatrix<W, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(watcher: W) -> Self {
        Self {
            watcher,
            keys: [[KeyDebounce::default(); ROW]; COL],
        }
    }

    /// Debounce every key on its new reading like `DefaultDebouncer`: a key changes once it has read
    /// differently from its reported state for `DEBOUNCE_TIME`.
    async fn debounce(&mut self) {
        let now = Instant::now();
        for col in 0..COL {
            for row in 0..ROW {
                let pos = KeyPos {
                    row: row as u8,
                    col: col as u8,
                };
                // The watcher may have ended a debounce while the CPU slept, so the key changes before
                // this reading counts. A reading that differs again starts a new debounce.
                let key = self.keys[col][row];
                if key.changed_at.is_some_and(|at| now - at >= DEBOUNCE_TIME) {
                    self.report(pos, !key.pressed).await;
                }
                let key = &mut self.keys[col][row];
                if key.active == key.pressed {
                    key.changed_at = None;
                } else {
                    key.changed_at.get_or_insert(now);
                }
            }
        }
    }

    /// Watch the keys, or poll if the watcher can't take them all.
    fn choose_wait(&mut self) -> Wait<'_, W, W::Watch<'_>> {
        if !self.keys.iter().flatten().any(KeyDebounce::needs_watching) {
            return Wait::AnyKey(&mut self.watcher);
        }
        match self.watcher.get_watch(&mut self.keys) {
            Some(watch) => Wait::Watch(watch),
            None => Wait::Poll,
        }
    }

    async fn report(&mut self, pos: KeyPos, pressed: bool) {
        let (row, col) = (pos.row as usize, pos.col as usize);
        let key = &mut self.keys[col][row];
        key.pressed = pressed;
        key.changed_at = None;
        let event = KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, pressed);
        publish_event_async(event).await;
    }
}

impl<W: KeyWatcher<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Runnable for WatchedMatrix<W, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            self.watcher.scan(&mut self.keys);
            self.debounce().await;
            match self.choose_wait() {
                Wait::AnyKey(watcher) => watcher.wait_for_any_key().await,
                Wait::Poll => Timer::after(SCAN_INTERVAL).await,
                Wait::Watch(watch) => watch.wait().await,
            }
        }
    }
}
