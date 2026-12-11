//! The scan path of the `fast-matrix` branch (27 Mar 2026), ported for the scan-rate test build: col2row only. Each
//! output pin's inputs come from one read of each GPIO port, and [`ParallelDebouncer`] debounces 32 keys per word.

use core::arch::asm;

use embassy_nrf::pac;
use embedded_hal::digital::OutputPin;

use super::ScanRate;
use crate::core_traits::Runnable;
use crate::debounce::parallel_debouncer::ParallelDebouncer;
use crate::event::{KeyboardEvent, publish_event_async};

/// A key changes after this many scans that read it changed, as on the `fast-matrix` branch.
const DEBOUNCE_SCANS: usize = 20;
const COUNTER_BITS: usize = 5;

pub struct FastMatrix<
    In,
    Out: OutputPin,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize = 0,
    const COL_OFFSET: usize = 0,
> {
    /// Held only to keep the input pins configured; the scan reads the port registers.
    _row_pins: [In; ROW],
    /// GPIO number of each input pin: `port * 32 + pin`.
    row_numbers: [u8; ROW],
    col_pins: [Out; COL],
    debouncer: ParallelDebouncer<WORDS, COUNTER_BITS, DEBOUNCE_SCANS>,
    rate: ScanRate,
}

impl<
    In,
    Out: OutputPin,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> FastMatrix<In, Out, ROW, COL, WORDS, ROW_OFFSET, COL_OFFSET>
{
    pub fn new(row_pins: [In; ROW], col_pins: [Out; COL], row_numbers: [u8; ROW]) -> Self {
        const { core::assert!(ROW * COL <= WORDS * 32, "WORDS must hold a bit per key") };
        Self {
            _row_pins: row_pins,
            row_numbers,
            col_pins,
            debouncer: ParallelDebouncer::new(),
            rate: ScanRate::new("fast matrix"),
        }
    }

    /// Read every key, bit `col * ROW + row`.
    #[inline]
    fn scan(&mut self) -> [u32; WORDS] {
        let mut state = [0; WORDS];
        for (col, col_pin) in self.col_pins.iter_mut().enumerate() {
            col_pin.set_high().ok();
            // At 64 MHz, 2 cycles are about 31 ns for the input pins to rise.
            unsafe { asm!(".rept 2", "nop", ".endr", options(nomem, nostack, preserves_flags)) };
            let ports = [pac::P0.in_().read().0, pac::P1.in_().read().0];
            col_pin.set_low().ok();
            let mut any_high = false;
            for (row, &number) in self.row_numbers.iter().enumerate() {
                let high = ports[usize::from(number / 32)] >> (number % 32) & 1 != 0;
                let key = col * ROW + row;
                state[key / 32] |= u32::from(high) << (key % 32);
                any_high |= high;
            }
            if any_high {
                // About 203 ns for a raised input pin to fall through its pull-down before the next output pin.
                unsafe { asm!(".rept 13", "nop", ".endr", options(nomem, nostack, preserves_flags)) };
            }
        }
        state
    }
}

impl<
    In,
    Out: OutputPin,
    const ROW: usize,
    const COL: usize,
    const WORDS: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> Runnable for FastMatrix<In, Out, ROW, COL, WORDS, ROW_OFFSET, COL_OFFSET>
{
    async fn run(&mut self) -> ! {
        loop {
            let state = self.scan();
            for (key, pressed) in self.debouncer.debounce(state).get_event_iter() {
                let (col, row) = (key / ROW, key % ROW);
                publish_event_async(KeyboardEvent::key(
                    (row + ROW_OFFSET) as u8,
                    (col + COL_OFFSET) as u8,
                    pressed,
                ))
                .await;
            }
            self.rate.yield_after_scan().await;
        }
    }
}
