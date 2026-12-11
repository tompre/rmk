#[cfg(feature = "async_matrix")]
use embassy_futures::select::select_array;
#[cfg(feature = "async_matrix")]
use embassy_time::Timer;
use embedded_hal::digital::{InputPin, OutputPin};
use rmk_macro::input_device;

use crate::core_traits::Runnable;
pub use crate::debounce::KeyState;
use crate::debounce::{DebounceState, DebouncerTrait};
pub use crate::driver::gpio::MatrixInputPin;
use crate::event::{KeyboardEvent, publish_event_async};
use crate::input_device::InputDevice;
#[cfg(feature = "host_lock")]
pub use crate::keymap::MatrixState;
pub mod bidirectional_matrix;
#[cfg(feature = "_nrf")]
pub mod fast;
pub mod direct_pin;
pub mod hc595_matrix;

/// MatrixTrait is the trait for keyboard matrix.
///
/// The keyboard matrix is a 2D matrix of keys that scans physical switches and tracks pressed states.
pub trait MatrixTrait<const ROW: usize, const COL: usize>: InputDevice {
    #[cfg(feature = "async_matrix")]
    async fn wait_for_key(&mut self);
}

pub trait RowPins<const COL2ROW: bool> {
    type RowPinsType;
}
pub trait ColPins<const COL2ROW: bool> {
    type ColPinsType;
}

pub trait MatrixOutputPins<Out: OutputPin> {
    fn get_output_pins(&self) -> &[Out];
    fn get_output_pins_mut(&mut self) -> &mut [Out];
}

pub trait MatrixInputPins<In: InputPin> {
    fn get_input_pins(&self) -> &[In];
    fn get_input_pins_mut(&mut self) -> &mut [In];
    #[cfg(feature = "async_matrix")]
    async fn wait_input_pins(&mut self);
}

/// Matrix is the physical pcb layout of the keyboard matrix.
pub struct Matrix<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const COL2ROW: bool,
    const ROW_OFFSET: usize = 0,
    const COL_OFFSET: usize = 0,
> where
    Self: RowPins<COL2ROW>,
    Self: ColPins<COL2ROW>,
{
    /// Row pins of the pcb matrix
    row_pins: <Self as RowPins<COL2ROW>>::RowPinsType,
    /// Column pins of the pcb matrix
    col_pins: <Self as ColPins<COL2ROW>>::ColPinsType,
    /// Debouncer
    debouncer: D,
    /// Pressed state for each key
    key_states: [[KeyState; ROW]; COL],
    /// Current scan pos: (out_idx, in_idx)
    scan_pos: (usize, usize),
    /// Re-scan needed flag
    #[cfg(feature = "async_matrix")]
    rescan_needed: bool,
    /// Scan-rate measurement for a test build.
    rate: ScanRate,
}

/// Scan-rate measurement for a test build: complete scans and CPU cycles in the current one-minute window. The cycle
/// counter stops while the CPU sleeps, so the cycle averages count only the time the CPU runs.
#[derive(Default)]
pub(crate) struct ScanRate {
    label: &'static str,
    scans: u32,
    window_start_ms: u32,
    /// Cycles from the end of one yield to the start of the next: the scan itself.
    scan_cycles: u64,
    /// The fewest cycles of a scan in the window: one that no interrupt landed in.
    scan_min_cycles: u32,
    /// Cycles spent in the yield: the executor and everything it polls.
    yield_cycles: u64,
    yield_end: u32,
}

impl ScanRate {
    pub(crate) fn new(label: &'static str) -> Self {
        // The test build owns the cycle counter; nothing else in the firmware uses it.
        #[cfg(target_arch = "arm")]
        {
            let mut core = unsafe { cortex_m::Peripherals::steal() };
            core.DCB.enable_trace();
            core.DWT.enable_cycle_counter();
        }
        Self {
            label,
            yield_end: Self::cycles(),
            ..Self::default()
        }
    }

    /// The CPU cycle counter; 0 on the host, where the tests run.
    fn cycles() -> u32 {
        #[cfg(target_arch = "arm")]
        return cortex_m::peripheral::DWT::cycle_count();
        #[cfg(not(target_arch = "arm"))]
        0
    }

    /// Yield to the executor after a complete scan, and log the averages every minute. The clock is read only every
    /// 1024 scans, so reading it barely slows the scan.
    pub(crate) async fn yield_after_scan(&mut self) {
        let yield_start = Self::cycles();
        let scan = yield_start.wrapping_sub(self.yield_end);
        self.scan_cycles += u64::from(scan);
        // `Default` starts the minimum at 0.
        self.scan_min_cycles = if self.scans == 0 { scan } else { self.scan_min_cycles.min(scan) };
        embassy_futures::yield_now().await;
        self.yield_end = Self::cycles();
        self.yield_cycles += u64::from(self.yield_end.wrapping_sub(yield_start));

        self.scans += 1;
        if self.scans % 1024 != 0 {
            return;
        }
        let now = embassy_time::Instant::now().as_millis() as u32;
        let elapsed = now.wrapping_sub(self.window_start_ms);
        if elapsed < 60_000 {
            return;
        }
        let scans = u64::from(self.scans);
        // The CPU runs at 64 MHz: 64 cycles per µs. Hundredths of a µs, as the log has no floats.
        let avg = |cycles: u64| cycles * 100 / 64 / scans;
        let (scan, yielded) = (avg(self.scan_cycles), avg(self.yield_cycles));
        info!(
            "{}: {} complete scans/s over the last {} ms ({} scans); per scan: scan {}.{:02} µs ({} cycles, fewest {}), yield {}.{:02} µs",
            self.label,
            scans * 1000 / u64::from(elapsed),
            elapsed,
            scans,
            scan / 100,
            scan % 100,
            self.scan_cycles / scans,
            self.scan_min_cycles,
            yielded / 100,
            yielded % 100
        );
        *self = Self {
            label: self.label,
            window_start_ms: now,
            yield_end: self.yield_end,
            ..Self::default()
        };
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> RowPins<true> for Matrix<In, Out, D, ROW, COL, true, ROW_OFFSET, COL_OFFSET>
{
    type RowPinsType = [In; ROW];
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> RowPins<false> for Matrix<In, Out, D, ROW, COL, false, ROW_OFFSET, COL_OFFSET>
{
    type RowPinsType = [Out; ROW];
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> ColPins<false> for Matrix<In, Out, D, ROW, COL, false, ROW_OFFSET, COL_OFFSET>
{
    type ColPinsType = [In; COL];
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> ColPins<true> for Matrix<In, Out, D, ROW, COL, true, ROW_OFFSET, COL_OFFSET>
{
    type ColPinsType = [Out; COL];
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> MatrixOutputPins<Out> for Matrix<In, Out, D, ROW, COL, true, ROW_OFFSET, COL_OFFSET>
{
    fn get_output_pins(&self) -> &[Out] {
        &self.col_pins
    }

    fn get_output_pins_mut(&mut self) -> &mut [Out] {
        &mut self.col_pins
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> MatrixOutputPins<Out> for Matrix<In, Out, D, ROW, COL, false, ROW_OFFSET, COL_OFFSET>
{
    fn get_output_pins(&self) -> &[Out] {
        &self.row_pins
    }

    fn get_output_pins_mut(&mut self) -> &mut [Out] {
        &mut self.row_pins
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> MatrixInputPins<In> for Matrix<In, Out, D, ROW, COL, true, ROW_OFFSET, COL_OFFSET>
{
    fn get_input_pins(&self) -> &[In] {
        &self.row_pins
    }

    fn get_input_pins_mut(&mut self) -> &mut [In] {
        &mut self.row_pins
    }

    #[cfg(feature = "async_matrix")]
    async fn wait_input_pins(&mut self) {
        let futs = self.row_pins.each_mut().map(|input_pin| input_pin.wait_for_high());
        let _ = select_array(futs).await;
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> MatrixInputPins<In> for Matrix<In, Out, D, ROW, COL, false, ROW_OFFSET, COL_OFFSET>
{
    fn get_input_pins(&self) -> &[In] {
        &self.col_pins
    }

    fn get_input_pins_mut(&mut self) -> &mut [In] {
        &mut self.col_pins
    }

    #[cfg(feature = "async_matrix")]
    async fn wait_input_pins(&mut self) {
        let futs = self.col_pins.each_mut().map(|input_pin| input_pin.wait_for_high());
        let _ = select_array(futs).await;
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const COL2ROW: bool,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> Matrix<In, Out, D, ROW, COL, COL2ROW, ROW_OFFSET, COL_OFFSET>
where
    Self: RowPins<COL2ROW>,
    Self: ColPins<COL2ROW>,
{
    const OUTPUT_PIN_NUM: usize = const { if COL2ROW { COL } else { ROW } };
    const INPUT_PIN_NUM: usize = const { if COL2ROW { ROW } else { COL } };

    /// Create a matrix from input and output pins.
    pub fn new(
        row_pins: <Self as RowPins<COL2ROW>>::RowPinsType,
        col_pins: <Self as ColPins<COL2ROW>>::ColPinsType,
        debouncer: D,
    ) -> Self {
        Matrix {
            row_pins,
            col_pins,
            debouncer,
            key_states: [[KeyState::new(); ROW]; COL],
            scan_pos: (0, 0),
            #[cfg(feature = "async_matrix")]
            rescan_needed: false,
            rate: ScanRate::new("matrix"),
        }
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const COL2ROW: bool,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> InputDevice for Matrix<In, Out, D, ROW, COL, COL2ROW, ROW_OFFSET, COL_OFFSET>
where
    Self: RowPins<COL2ROW>,
    Self: ColPins<COL2ROW>,
    Self: MatrixOutputPins<Out>,
    Self: MatrixInputPins<In>,
{
    type Event = KeyboardEvent;

    async fn read_event(&mut self) -> Self::Event {
        loop {
            let (out_idx_start, in_idx_start) = self.scan_pos;

            // Scan matrix and send report
            for out_idx in out_idx_start..Self::OUTPUT_PIN_NUM {
                // Select the matrix output before sampling its inputs.
                if let Some(out_pin) = self.get_output_pins_mut().get_mut(out_idx) {
                    out_pin.set_high().ok();
                }
                let in_start = if out_idx == out_idx_start { in_idx_start } else { 0 };

                for in_idx in in_start..Self::INPUT_PIN_NUM {
                    let in_pin_state = if let Some(in_pin) = self.get_input_pins_mut().get_mut(in_idx) {
                        in_pin.is_high().ok().unwrap_or_default()
                    } else {
                        false
                    };
                    // Check input pins and debounce
                    // Convert in_idx/out_idx to row_idx/col_idx based on COL2ROW
                    let (row_idx, col_idx) = if COL2ROW { (in_idx, out_idx) } else { (out_idx, in_idx) };
                    let debounce_state = self.debouncer.detect_change_with_debounce(
                        row_idx,
                        col_idx,
                        in_pin_state,
                        &self.key_states[col_idx][row_idx],
                    );

                    if let DebounceState::Debounced = debounce_state {
                        self.key_states[col_idx][row_idx].toggle_pressed();
                        self.scan_pos = (out_idx, in_idx);
                        #[cfg(feature = "async_matrix")]
                        {
                            self.rescan_needed = true;
                        }
                        // Pull it back to low before returning
                        if let Some(out_pin) = self.get_output_pins_mut().get_mut(out_idx) {
                            out_pin.set_low().ok();
                        }
                        return KeyboardEvent::key(
                            (row_idx + ROW_OFFSET) as u8,
                            (col_idx + COL_OFFSET) as u8,
                            self.key_states[col_idx][row_idx].pressed,
                        );
                    }

                    // If there's key still pressed, always refresh the self.scan_start
                    #[cfg(feature = "async_matrix")]
                    if self.key_states[col_idx][row_idx].pressed || matches!(debounce_state, DebounceState::InProgress)
                    {
                        self.rescan_needed = true;
                    }
                }

                // Pull it back to low
                if let Some(out_pin) = self.get_output_pins_mut().get_mut(out_idx) {
                    out_pin.set_low().ok();
                }
            }

            #[cfg(feature = "async_matrix")]
            {
                if self.rescan_needed {
                    // Bound active polling while retaining GPIO-only wake when idle.
                    Timer::after_micros(u64::from(crate::MATRIX_SCAN_INTERVAL_US)).await;
                }
                if !self.rescan_needed {
                    self.wait_for_key().await;
                    // A spurious level or immediate I/O error must still yield.
                    embassy_futures::yield_now().await;
                }
                self.rescan_needed = false;
            }
            // Scan-rate test build: a plain yield instead of the scan-interval timer.
            #[cfg(not(feature = "async_matrix"))]
            self.rate.yield_after_scan().await;
            self.scan_pos = (0, 0);
        }
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const COL2ROW: bool,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> Runnable for Matrix<In, Out, D, ROW, COL, COL2ROW, ROW_OFFSET, COL_OFFSET>
where
    Self: RowPins<COL2ROW>,
    Self: ColPins<COL2ROW>,
    Self: MatrixOutputPins<Out>,
    Self: MatrixInputPins<In>,
{
    async fn run(&mut self) -> ! {
        loop {
            let event = self.read_event().await;
            publish_event_async(event).await;
        }
    }
}

impl<
    In: MatrixInputPin,
    Out: OutputPin,
    D: DebouncerTrait<ROW, COL>,
    const ROW: usize,
    const COL: usize,
    const COL2ROW: bool,
    const ROW_OFFSET: usize,
    const COL_OFFSET: usize,
> MatrixTrait<ROW, COL> for Matrix<In, Out, D, ROW, COL, COL2ROW, ROW_OFFSET, COL_OFFSET>
where
    Self: RowPins<COL2ROW>,
    Self: ColPins<COL2ROW>,
    Self: MatrixOutputPins<Out>,
    Self: MatrixInputPins<In>,
{
    #[cfg(feature = "async_matrix")]
    async fn wait_for_key(&mut self) {
        // First, set all output pins to high
        for out in self.get_output_pins_mut().iter_mut() {
            out.set_high().ok();
        }

        // Wait for any key press
        self.wait_input_pins().await;

        // Set all output pins back to low
        for out in self.get_output_pins_mut().iter_mut() {
            out.set_low().ok();
        }
    }
}

#[input_device(publish = KeyboardEvent)]
pub struct TestMatrix<const ROW: usize, const COL: usize> {
    last: bool,
}
impl<const ROW: usize, const COL: usize> Default for TestMatrix<ROW, COL> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const ROW: usize, const COL: usize> TestMatrix<ROW, COL> {
    pub fn new() -> Self {
        Self { last: false }
    }

    async fn read_keyboard_event(&mut self) -> KeyboardEvent {
        if self.last {
            embassy_time::Timer::after_millis(100).await;
        } else {
            embassy_time::Timer::after_secs(5).await;
        }
        self.last = !self.last;
        KeyboardEvent::key(0, 0, self.last)
    }
}

impl<const ROW: usize, const COL: usize> MatrixTrait<ROW, COL> for TestMatrix<ROW, COL> {
    #[cfg(feature = "async_matrix")]
    async fn wait_for_key(&mut self) {}
}
