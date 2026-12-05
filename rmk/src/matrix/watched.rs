//! A matrix that keeps the debounce state in RAM and hands the held keys to a [`KeyWatcher`] while the
//! CPU sleeps. The watcher samples them in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use embassy_time::{Duration, Instant, Timer};
use heapless::Vec;

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::debounce::KeyState;
use crate::event::{KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

/// Most keys any watcher can watch at once. More keys are polled in software.
const MAX_WATCHED: usize = 8;
const DEBOUNCE_TIME: Duration = Duration::from_millis(DEBOUNCE_THRESHOLD as u64);

#[derive(Clone, Copy, PartialEq, Eq)]
pub struct KeyPos {
    pub row: usize,
    pub col: usize,
}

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

    /// Whether the hardware can watch all of `keys` at once.
    fn fits(&self, keys: &[WatchedKey]) -> bool;

    /// Load the keys' debounce state into the hardware and sleep until one of them may have changed, a
    /// new key is pressed, or `until`. Then write what the hardware sampled back into `changed_at`.
    async fn watch(&mut self, keys: &mut [WatchedKey], until: Option<Instant>);
}

pub struct WatchedMatrix<W, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    watcher: W,
    key_states: [[KeyState; ROW]; COL],
    changed_at: [[Option<Instant>; ROW]; COL],
}

impl<W: KeyWatcher<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    WatchedMatrix<W, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(watcher: W) -> Self {
        Self {
            watcher,
            key_states: [[KeyState::new(); ROW]; COL],
            changed_at: [[None; ROW]; COL],
        }
    }

    /// Debounce every key on its new reading like `DefaultDebouncer`: a key changes once it has read
    /// differently from its reported state for `DEBOUNCE_TIME`.
    async fn debounce(&mut self, key_active: &[[bool; ROW]; COL]) {
        let now = Instant::now();
        for col in 0..COL {
            for row in 0..ROW {
                let active = key_active[col][row];
                let changed_at = &mut self.changed_at[col][row];
                if active == self.key_states[col][row].pressed {
                    *changed_at = None;
                } else if now - *changed_at.get_or_insert(now) >= DEBOUNCE_TIME {
                    self.report(KeyPos { row, col }, active).await;
                }
            }
        }
    }

    /// Sleep until a key may need debouncing: until any key is pressed if none is active or pressed, in
    /// the watcher if the keys fit it, or for one scan interval otherwise.
    async fn sleep(&mut self, key_active: &[[bool; ROW]; COL]) {
        let mut keys: Vec<WatchedKey, { MAX_WATCHED + 1 }> = (0..COL)
            .flat_map(|col| (0..ROW).map(move |row| KeyPos { row, col }))
            .filter(|pos| key_active[pos.col][pos.row] || self.key_states[pos.col][pos.row].pressed)
            .map(|pos| WatchedKey {
                pos,
                pressed: self.key_states[pos.col][pos.row].pressed,
                active: key_active[pos.col][pos.row],
                changed_at: self.changed_at[pos.col][pos.row],
            })
            .take(MAX_WATCHED + 1)
            .collect();
        if keys.is_empty() {
            self.watcher.wait_for_any_key().await;
            return;
        }
        if keys.len() > MAX_WATCHED || !self.watcher.fits(&keys) {
            Timer::after(Duration::from_micros(u64::from(crate::MATRIX_SCAN_INTERVAL_US))).await;
            return;
        }

        let press_deadline = keys
            .iter()
            .filter(|key| !key.pressed)
            .filter_map(|key| key.changed_at)
            .min()
            .map(|at| at + DEBOUNCE_TIME);
        self.watcher.watch(&mut keys, press_deadline).await;

        let now = Instant::now();
        for key in &keys {
            // The hardware sampled before the next scan, so a release it confirmed wins over a pressed
            // reading, which then debounces as a new press.
            if key.pressed && key.changed_at.is_some_and(|at| now - at >= DEBOUNCE_TIME) {
                self.report(key.pos, false).await;
            } else {
                self.changed_at[key.pos.col][key.pos.row] = key.changed_at;
            }
        }
    }

    async fn report(&mut self, pos: KeyPos, pressed: bool) {
        self.key_states[pos.col][pos.row].pressed = pressed;
        self.changed_at[pos.col][pos.row] = None;
        let event = KeyboardEvent::key((pos.row + ROW_OFFSET) as u8, (pos.col + COL_OFFSET) as u8, pressed);
        publish_event_async(event).await;
    }
}

impl<W: KeyWatcher<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Runnable for WatchedMatrix<W, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let key_active = self.watcher.scan();
            self.debounce(&key_active).await;
            self.sleep(&key_active).await;
        }
    }
}
