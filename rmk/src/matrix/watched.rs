//! A matrix that keeps the debounce state in RAM and hands the held keys to a [`KeyWatcher`] while the
//! CPU sleeps. The watcher samples them in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use embassy_time::{Duration, Instant, Timer};
use heapless::Vec;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::debounce::KeyState;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// Most keys any watcher can watch at once. More keys are polled in software.
pub const MAX_WATCHED: usize = 8;
const DEBOUNCE_TIME: Duration = Duration::from_millis(DEBOUNCE_THRESHOLD as u64);
const SCAN_INTERVAL: Duration = Duration::from_micros(crate::MATRIX_SCAN_INTERVAL_US as u64);

/// A key the watcher debounces, with its debounce state.
#[derive(Clone, Copy)]
pub struct WatchedKey {
    pub pos: KeyPos,
    /// Reported pressed, so the watcher debounces its release. Otherwise it debounces its press.
    pub pressed: bool,
    /// Read active at the last scan.
    pub active: bool,
    /// When the key started to read differently from `pressed`, as in `DefaultDebouncer`.
    pub changed_at: Option<Instant>,
}

/// Hardware that keeps debouncing held keys while the CPU sleeps.
pub trait KeyWatcher<const ROW: usize, const COL: usize> {
    /// Read whether each key is active, indexed `[col][row]`.
    fn scan(&mut self) -> [[bool; ROW]; COL];

    /// Sleep until any key is pressed.
    async fn wait_for_any_key(&mut self);

    /// Load the keys' debounce state into the hardware and wire it to watch them, or return `None` if
    /// the hardware can't watch them all at once. Dropping the watch undoes the wiring.
    fn get_watch(&mut self, keys: Vec<WatchedKey, MAX_WATCHED>) -> Option<Self::Watch<'_>>;

    type Watch<'a>: Watch
    where
        Self: 'a;
}

/// Keys wired into the hardware.
pub trait Watch {
    /// Sleep until a watched key may have changed or a new key is pressed. Then return the keys with
    /// what the hardware sampled written into their `changed_at`.
    async fn wait(self) -> Vec<WatchedKey, MAX_WATCHED>;
}

/// How the matrix waits for the next change.
enum Wait<'a, W, T> {
    /// No key is active or pressed: sleep in the watcher until any key is pressed.
    AnyKey(&'a mut W),
    /// The keys don't fit the watcher: scan again after one scan interval.
    Poll,
    /// The watcher debounces the keys while the CPU sleeps.
    Watch(T),
}

pub struct WatchedMatrix<W, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    watcher: W,
    keys: Keys<ROW, COL, ROW_OFFSET, COL_OFFSET>,
}

impl<W: KeyWatcher<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    WatchedMatrix<W, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(watcher: W) -> Self {
        Self {
            watcher,
            keys: Keys {
                states: [[KeyState::new(); ROW]; COL],
                changed_at: [[None; ROW]; COL],
            },
        }
    }
}

impl<W: KeyWatcher<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Runnable for WatchedMatrix<W, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let key_active = self.watcher.scan();
            self.keys.debounce(&key_active).await;
            match self.keys.choose_wait(&mut self.watcher, &key_active) {
                Wait::AnyKey(watcher) => watcher.wait_for_any_key().await,
                Wait::Poll => Timer::after(SCAN_INTERVAL).await,
                Wait::Watch(watch) => self.keys.watch(watch).await,
            }
        }
    }
}

/// The debounce state of every key. It is kept apart from the watcher, so a watch can borrow the
/// watcher while this state takes over what the watch sampled.
struct Keys<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize> {
    /// Reported state of each key.
    states: [[KeyState; ROW]; COL],
    /// When each key started to read differently from its reported state, as in `DefaultDebouncer`.
    changed_at: [[Option<Instant>; ROW]; COL],
}

impl<const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Keys<ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    /// Debounce every key on its new reading like `DefaultDebouncer`: a key changes once it has read
    /// differently from its reported state for `DEBOUNCE_TIME`.
    async fn debounce(&mut self, key_active: &[[bool; ROW]; COL]) {
        let now = Instant::now();
        for col in 0..COL {
            for row in 0..ROW {
                let active = key_active[col][row];
                let changed_at = &mut self.changed_at[col][row];
                if active == self.states[col][row].pressed {
                    *changed_at = None;
                } else if now - *changed_at.get_or_insert(now) >= DEBOUNCE_TIME {
                    let pos = KeyPos {
                        row: row as u8,
                        col: col as u8,
                    };
                    self.report(pos, active).await;
                }
            }
        }
    }

    /// Watch every key that is active or reported pressed, or poll if the watcher can't take them all.
    fn choose_wait<'w, W: KeyWatcher<ROW, COL>>(
        &self,
        watcher: &'w mut W,
        key_active: &[[bool; ROW]; COL],
    ) -> Wait<'w, W, W::Watch<'w>> {
        let mut keys = Vec::new();
        for col in 0..COL {
            for row in 0..ROW {
                let active = key_active[col][row];
                let pressed = self.states[col][row].pressed;
                if !active && !pressed {
                    continue;
                }
                let key = WatchedKey {
                    pos: KeyPos {
                        row: row as u8,
                        col: col as u8,
                    },
                    pressed,
                    active,
                    changed_at: self.changed_at[col][row],
                };
                if keys.push(key).is_err() {
                    return Wait::Poll;
                }
            }
        }
        if keys.is_empty() {
            return Wait::AnyKey(watcher);
        }
        match watcher.get_watch(keys) {
            Some(watch) => Wait::Watch(watch),
            None => Wait::Poll,
        }
    }

    /// Sleep in the watch, then take over what it sampled.
    async fn watch(&mut self, watch: impl Watch) {
        let sampled = watch.wait().await;
        let now = Instant::now();
        for key in &sampled {
            // The hardware sampled before the next scan, so a release it confirmed wins over a pressed
            // reading, which then debounces as a new press.
            if key.pressed && key.changed_at.is_some_and(|at| now - at >= DEBOUNCE_TIME) {
                self.report(key.pos, false).await;
            } else {
                self.changed_at[key.pos.col as usize][key.pos.row as usize] = key.changed_at;
            }
        }
    }

    async fn report(&mut self, pos: KeyPos, pressed: bool) {
        let (row, col) = (pos.row as usize, pos.col as usize);
        self.states[col][row].pressed = pressed;
        self.changed_at[col][row] = None;
        let event = KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, pressed);
        publish_event_async(event).await;
    }
}
