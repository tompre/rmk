//! A matrix that keeps the debounce state in RAM and hands it to a [`WatchedMatrixDriver`] while the CPU sleeps.
//! The driver samples the held keys in hardware and wakes the CPU only when a key may have changed,
//! so the CPU doesn't wake every scan interval while keys are held.

use core::num::NonZeroU16;

use embassy_time::{Duration, Instant, Timer};

use crate::DEBOUNCE_THRESHOLD;
use crate::core_traits::Runnable;
use crate::event::{KeyPos, KeyboardEvent, publish_event_async};

#[cfg(feature = "nrf52840")]
pub mod nrf_ppi;

const SCAN_INTERVAL: Duration = Duration::from_micros(crate::MATRIX_SCAN_INTERVAL_US as u64);

/// The debounce state of one key. A debouncing key holds when it started to read differently from its
/// reported state, and changes once that is `DEBOUNCE_THRESHOLD` ms ago, as in `DefaultDebouncer`.
#[derive(Clone, Copy, Default)]
pub enum KeyState {
    #[default]
    Released,
    /// Reported released, reads pressed since the time: its press debounces.
    Pressing(Millis),
    Pressed,
    /// Reported pressed, reads released since the time: its release debounces.
    Releasing(Millis),
}

impl KeyState {
    /// Reported pressed.
    pub fn pressed(&self) -> bool {
        matches!(self, Self::Pressed | Self::Releasing(_))
    }

    /// Read pressed at the last scan.
    pub fn active(&self) -> bool {
        matches!(self, Self::Pressing(_) | Self::Pressed)
    }

    /// When the key started to read differently from its reported state.
    pub fn changed_at(&self) -> Option<Millis> {
        match self {
            Self::Pressing(at) | Self::Releasing(at) => Some(*at),
            Self::Released | Self::Pressed => None,
        }
    }

    /// A key that isn't released is debouncing or held.
    pub fn needs_watching(&self) -> bool {
        !matches!(self, Self::Released)
    }
}

/// A time in milliseconds that wraps every ~65 s, as in `DefaultDebouncer`. It is never 0, so a
/// [`KeyState`] holding one fits in 4 bytes. It times only debounces, which end long before a wrap.
#[derive(Clone, Copy)]
pub struct Millis(NonZeroU16);

impl Millis {
    pub fn now() -> Self {
        Self::new(Instant::now().as_millis() as u16)
    }

    /// `ms` milliseconds before `self`.
    pub fn minus(self, ms: u16) -> Self {
        Self::new(self.0.get().wrapping_sub(ms))
    }

    /// Milliseconds from `earlier` to `self`.
    pub fn since(self, earlier: Self) -> u16 {
        self.0.get().wrapping_sub(earlier.0.get())
    }

    /// Takes 0 as 1, which puts a debounce 1 ms off once per wrap.
    fn new(ms: u16) -> Self {
        Self(NonZeroU16::new(ms).unwrap_or(NonZeroU16::MIN))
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
    fn add(&mut self, pos: KeyPos, key: &KeyState) -> bool;

    /// Load the keys' debounce state into the hardware and let it watch them while the CPU sleeps, until a
    /// watched key may have changed or a new key is pressed. Then return what the hardware sampled for
    /// each added key. Dropping the future undoes the wiring.
    async fn watch(self) -> impl IntoIterator<Item = Sample>;
}

/// What the hardware sampled for a watched key. It is all a key watcher can report: the matrix alone
/// decides when a key changes.
pub struct Sample {
    pub pos: KeyPos,
    /// When the key started to read differently from its reported state, as in [`KeyState`].
    pub changed_at: Option<Millis>,
}

pub struct WatchedMatrix<D, const ROW: usize, const COL: usize, const ROW_OFFSET: usize = 0, const COL_OFFSET: usize = 0>
{
    driver: D,
    /// The debounce state of every key, indexed `[col][row]`.
    keys: [[KeyState; ROW]; COL],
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
    /// differently from its reported state for `DEBOUNCE_THRESHOLD` ms.
    async fn debounce(&mut self, key_active: &[[bool; ROW]; COL]) {
        let now = Millis::now();
        for col in 0..COL {
            for row in 0..ROW {
                let key = &mut self.keys[col][row];
                // A debounce ends once it has run for `DEBOUNCE_THRESHOLD` ms, even if this reading
                // went back: the key watcher may have ended it while the CPU slept, before this reading.
                if key.changed_at().is_some_and(|at| now.since(at) >= DEBOUNCE_THRESHOLD) {
                    *key = if key.pressed() {
                        KeyState::Released
                    } else {
                        KeyState::Pressed
                    };
                    let event = KeyboardEvent::key((row + ROW_OFFSET) as u8, (col + COL_OFFSET) as u8, key.pressed());
                    publish_event_async(event).await;
                }
                // A reading that differs from the reported state starts a debounce, one that matches ends it.
                *key = match (*key, key_active[col][row]) {
                    (KeyState::Released | KeyState::Pressing(_), false) => KeyState::Released,
                    (KeyState::Released, true) => KeyState::Pressing(now),
                    (KeyState::Pressed | KeyState::Releasing(_), true) => KeyState::Pressed,
                    (KeyState::Pressed, false) => KeyState::Releasing(now),
                    (debouncing, _) => debouncing,
                };
            }
        }
    }

    /// Wait for the next change. Sleep until any key is pressed if no key needs watching. Otherwise let
    /// the key watcher debounce the keys while the CPU sleeps, or poll if they don't fit it.
    async fn wait(&mut self) {
        if !self.keys.iter().flatten().any(KeyState::needs_watching) {
            return self.driver.wait_for_any_key().await;
        }
        let mut key_watcher = self.driver.key_watcher();
        for (col, keys_on_col) in self.keys.iter().enumerate() {
            for (row, key) in keys_on_col.iter().enumerate() {
                let pos = KeyPos {
                    row: row as u8,
                    col: col as u8,
                };
                if key.needs_watching() && !key_watcher.add(pos, key) {
                    return Timer::after(SCAN_INTERVAL).await;
                }
            }
        }
        for Sample { pos, changed_at } in key_watcher.watch().await {
            let key = &mut self.keys[pos.col as usize][pos.row as usize];
            *key = match (key.pressed(), changed_at) {
                (false, None) => KeyState::Released,
                (false, Some(at)) => KeyState::Pressing(at),
                (true, None) => KeyState::Pressed,
                (true, Some(at)) => KeyState::Releasing(at),
            };
        }
    }
}

impl<D: WatchedMatrixDriver<ROW, COL>, const ROW: usize, const COL: usize, const ROW_OFFSET: usize, const COL_OFFSET: usize>
    Runnable for WatchedMatrix<D, ROW, COL, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let key_active = self.driver.scan();
            self.debounce(&key_active).await;
            self.wait().await;
        }
    }
}
