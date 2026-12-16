//! Input device module for RMK
//!
//! This module defines the `InputDevice` trait, `Runnable` trait and several macros for running input devices and processors.
//! The `InputDevice` trait provides the interface for individual input devices, and the macros facilitate their concurrent execution.

use crate::core_traits::Runnable;

pub mod adc;
pub mod battery;
pub mod iqs5xx;
pub mod joystick;
pub mod pmw33xx;
pub mod pmw3610;
pub mod pointing;
pub mod rotary_encoder;

/// The trait for input devices.
///
/// This trait defines the interface for input devices in RMK.
/// Use the `#[input_device]` macro to automatically implement this trait.
///
/// # Example
/// ```rust
/// // For single-event devices, use the macro:
/// #[input_device(publish = BatteryEvent)]
/// struct MyInputDevice;
///
/// impl MyInputDevice {
///     // You MUST implement this read method for the published event.
///     // The method name follows the pattern: read_{event_name}_event
///     async fn read_battery_event(&mut self) -> BatteryEvent {
///         // Implementation for reading an event
///     }
/// }
///
/// // For multi-event devices, a derived enum should be used.
/// // **Note**: Wrapper enums only implement publish traits, not subscribe traits.
/// // This is because wrapper enums route events to their concrete type channels,
/// // and you should subscribe to the individual event types instead.
/// #[derive(Event)]
/// enum MultiDeviceEvent {
///     Battery(BatteryEvent),
///     Pointing(PointingEvent),
/// }
///
/// #[input_device(publish = MultiDeviceEvent)]
/// struct MyInputDevice;
///
/// impl MyInputDevice {
///     // Returns the `MultiDeviceEvent`
///     async fn read_multi_device_event(&mut self) -> MultiDeviceEvent {
///         // Implementation for reading multiple types of events
///     }
/// }
/// ```
pub trait InputDevice: Runnable {
    /// The event type produced by this input device
    type Event;

    /// Read the raw input event.
    /// Internal loops must yield or return, including on spurious readiness and I/O errors.
    async fn read_event(&mut self) -> Self::Event;
}

/// Run multiple tasks concurrently by calling each task's `run` method.
///
/// The `Runnable` trait is brought into scope for input devices and
/// processors. Types with an inherent `run` method, such as `BleTransport`,
/// can be included without implementing `Runnable`.
///
/// # Example
/// ```rust
/// // Define your runnables
/// let mut device = MyInputDevice::new();
/// let mut processor = MyProcessor::new();
///
/// // Run all runnables concurrently
/// run_all!(device, processor);
/// ```
#[macro_export]
macro_rules! run_all {
    ($( $dev:ident ),* $(,)*) => {{
        use $crate::core_traits::Runnable as _;
        $crate::join_all!(
            $(
                $dev.run()
            ),*
        )
    }};
}

/// Spawn each [`Runnable`](crate::core_traits::Runnable) runner into its own embassy task.
///
/// `name: Type` moves the local `name` into its task, `name: Type = expr` moves `expr`. A wake then polls only the
/// runner it is for, where [`run_all!`] polls every runner in the join. Embassy tasks can't be generic, so each
/// runner's concrete type has to be written out. The runner lives in a `StaticCell` and its task takes it as
/// `&'static mut`, because a by-value task argument is stored twice in the task's future.
///
/// The calling crate must depend on `embassy-executor`. Each runner lives in a `StaticCell`, so running the same
/// invocation more than once panics in `StaticCell::init`. Runners that can block concurrently on the same
/// single-waker primitive (such as an `embassy_sync::channel::Channel`) should share a task instead of being
/// spawned separately.
///
/// # Example
/// ```rust,ignore
/// let matrix = Matrix::<_, _, _, ROW, COL, true>::new(row_pins, col_pins, DefaultDebouncer::new());
/// spawn_runners!(
///     spawner,
///     matrix: Matrix<Input<'static, Async>, Output<'static>, DefaultDebouncer<ROW, COL>, ROW, COL, true>,
///     wpm: WpmProcessor = WpmProcessor::new(),
/// );
/// ```
#[macro_export]
macro_rules! spawn_runners {
    ($spawner:expr, $($name:ident: $ty:ty $(= $value:expr)?),+ $(,)?) => {{
        let __rmk_spawner = $spawner;
        $({
            // Bind the value outside the inner block so `async fn $name` cannot shadow a local of the same name.
            let __rmk_runner: $ty = $crate::spawn_runners!(@__value $name $(, $value)?);
            {
                #[::embassy_executor::task]
                async fn $name(runner: &'static mut $ty) {
                    use $crate::core_traits::Runnable as _;
                    runner.run().await;
                }
                static RUNNER: $crate::static_cell::StaticCell<$ty> = $crate::static_cell::StaticCell::new();
                __rmk_spawner.spawn($name(RUNNER.init(__rmk_runner)).unwrap());
            }
        })+
    }};
    (@__value $name:ident) => {
        $name
    };
    (@__value $name:ident, $value:expr) => {
        $value
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::event::KeyboardEvent;

    #[rmk_macro::input_device(publish = KeyboardEvent)]
    struct ReadyInput(u8);
    impl ReadyInput {
        async fn read_keyboard_event(&mut self) -> KeyboardEvent {
            self.0 += 1;
            assert!(self.0 <= 2, "input loop did not yield");
            KeyboardEvent::key(0, 0, true)
        }
    }

    #[test]
    fn ready_input_yields_without_subscribers() {
        let mut input = ReadyInput(0);
        assert!(embassy_futures::poll_once(input.run()).is_pending());
        assert_eq!(input.0, 1);
    }
}
