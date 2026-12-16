#[cfg(feature = "split")]
use core::cell::Cell;
use core::cell::RefCell;
use core::future::{Future, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use core::task::Poll;

use embassy_sync::blocking_mutex::Mutex;
#[cfg(feature = "_ble")]
use embassy_sync::watch::Watch;
#[cfg(feature = "split")]
use rmk_types::battery::BatteryStatus;
use rmk_types::ble::BleState;
#[cfg(feature = "_ble")]
use rmk_types::ble::BleStatus;
use rmk_types::connection::{ConnectionStatus, ConnectionType, UsbState};
use rmk_types::led_indicator::LedIndicator;
#[cfg(all(feature = "split", feature = "rynk"))]
use rmk_types::protocol::rynk::PeripheralStatus;

use crate::RawMutex;
#[cfg(feature = "split")]
use crate::event::{BatteryStatusEvent, PeripheralBatteryEvent, PeripheralConnectedEvent};
use crate::event::{ConnectionStatusChangeEvent, LedIndicatorEvent, publish_event};
use crate::hid::{HidReaderTrait, Report};

/// Timestamp of the last key action, the value is the number of seconds since the boot.
#[cfg(feature = "_ble")]
pub(crate) static LAST_KEY_TIMESTAMP: Watch<RawMutex, u32, { crate::NUM_HOST_LINKS }> = Watch::new();

/// LED states for the keyboard HID report (updated by `run_led_reader`).
pub(crate) static LOCK_LED_STATES: AtomicU8 = AtomicU8::new(0u8);

/// Latched keyboard sleep state (`true` = idle/sleeping, `false` = awake).
pub(crate) static SLEEPING_STATE: AtomicBool = AtomicBool::new(false);

/// Read the current host-driven lock LED state as a typed [`LedIndicator`].
pub(crate) fn current_led_indicator() -> LedIndicator {
    LedIndicator::from_bits(LOCK_LED_STATES.load(Ordering::Relaxed))
}

/// Single source of truth for transport state and routing. All writes go
/// through the mutator helpers below so the active-output cascade runs and
/// change events fire on every transition.
static CONNECTION_STATUS: Mutex<RawMutex, RefCell<ConnectionStatus>> =
    Mutex::new(RefCell::new(ConnectionStatus::new()));

pub(crate) fn active_transport() -> Option<ConnectionType> {
    CONNECTION_STATUS.lock(|c| c.borrow().decide_active())
}

/// Snapshot of the current connection status.
///
/// Nothing is retained on [`ConnectionStatusChangeEvent`]: subscribe before reading
/// this, or a transition landing in between is lost.
pub fn current_connection_status() -> ConnectionStatus {
    CONNECTION_STATUS.lock(|c| c.borrow().clone())
}

pub(crate) fn current_usb_state() -> UsbState {
    current_connection_status().usb
}

/// Current unibody/central sleep state for host polling and split synchronization.
pub(crate) fn current_sleep_state() -> bool {
    SLEEPING_STATE.load(Ordering::Acquire)
}

/// The selected BLE profile's status, with the same subscribe-first rule as [`current_connection_status`].
#[cfg(feature = "_ble")]
pub fn current_ble_status() -> BleStatus {
    current_connection_status().selected_profile()
}

/// Waits until `f` holds for the connection status, then returns that status.
#[cfg(feature = "_ble")]
pub(crate) async fn wait_for_connection_status(f: impl Fn(&ConnectionStatus) -> bool) -> ConnectionStatus {
    use crate::event::{EventSubscriber, SubscribableEvent};

    // Subscribe first, so a change made after the check below still wakes us.
    let mut changes = ConnectionStatusChangeEvent::subscriber();
    loop {
        let status = current_connection_status();
        if f(&status) {
            return status;
        }
        changes.next_event().await;
    }
}

/// Read-modify-write the connection status atomically.
pub(crate) fn update_status(f: impl FnOnce(&mut ConnectionStatus)) {
    let Some((prev, new)) = CONNECTION_STATUS.lock(|c| {
        let mut c = c.borrow_mut();
        let prev = c.clone();
        f(&mut c);
        (prev != *c).then(|| (prev, c.clone()))
    }) else {
        return;
    };

    let prev_active = prev.decide_active();
    let new_active = new.decide_active();

    if prev_active != new_active
        && let Some(prev_active) = prev_active
    {
        // Drain after the commit so any producer racing past the mutex reads
        // the new state and routes to the new channel rather than the one
        // about to be cleared.
        crate::channel::clear_and_release_report_channel(prev_active);
    }

    publish_event(ConnectionStatusChangeEvent(new));
}

pub fn set_usb_state(s: UsbState) {
    update_status(|c| c.usb = s);
}

pub(crate) fn set_ble_state(profile: u8, state: BleState) {
    update_status(|c| c.ble[profile as usize].state = state);
}

pub(crate) fn set_ble_bonded(profile: u8, bonded: bool) {
    update_status(|c| c.ble[profile as usize].bonded = bonded);
}

pub(crate) fn select_ble_profile(profile: u8) {
    update_status(|c| c.selected = profile);
}

/// Persistence is the caller's responsibility: `storage::store` the new
/// `ConnectionType`.
pub(crate) fn set_preferred_connection(t: ConnectionType) {
    update_status(|c| c.preferred = t);
}

/// Flip preferred transport (USB <-> BLE) and return the new preference.
/// Persistence is the caller's responsibility.
#[cfg(all(feature = "_ble", not(feature = "_no_usb")))]
pub(crate) fn toggle_preferred_connection() -> ConnectionType {
    let mut new = ConnectionType::Usb;
    update_status(|c| {
        c.preferred = match c.preferred {
            ConnectionType::Usb => ConnectionType::Ble,
            ConnectionType::Ble => ConnectionType::Usb,
        };
        new = c.preferred;
    });
    new
}

/// The selected BLE profile.
#[cfg(feature = "_ble")]
pub(crate) fn current_profile() -> u8 {
    CONNECTION_STATUS.lock(|c| c.borrow().selected)
}

fn active_report_channel() -> Option<(ConnectionType, &'static crate::channel::ReportChannel)> {
    let transport = active_transport()?;
    crate::channel::report_channel(transport).map(|ch| (transport, ch))
}

/// Reports generated while no transport is selected or no writer is subscribed are dropped.
pub(crate) async fn send_hid_report(report: Report) {
    let Some((transport, ch)) = active_report_channel() else {
        return;
    };
    // A BLE profile switch keeps the transport, but the report must not reach the new host.
    #[cfg(feature = "_ble")]
    let profile = current_profile();

    let Ok(publisher) = ch.publisher() else {
        if ch.immediate_publisher().try_publish(report).is_err() {
            warn!("Report channel publisher slots exhausted; dropping report");
        }
        return;
    };
    let mut send = pin!(publisher.publish(report));
    poll_fn(|cx| {
        if active_transport() != Some(transport) {
            return Poll::Ready(());
        }
        #[cfg(feature = "_ble")]
        if current_profile() != profile {
            return Poll::Ready(());
        }
        send.as_mut().poll(cx)
    })
    .await;
}

/// Never waits for queue space, so a steno send cannot stall the keyboard
/// task. A dropped report can lose or merge a stroke on the host; the next
/// report still restates every held key because steno reports are absolute.
pub(crate) fn try_send_hid_report(report: Report) {
    if let Some((_, ch)) = active_report_channel() {
        let _ = ch.immediate_publisher().try_publish(report);
    }
}

/// Drain LED indicator OUT reports from `reader` and republish them as
/// [`LedIndicatorEvent`]s whenever `kind` is the active output transport.
pub(crate) fn set_host_led_indicator(kind: ConnectionType, indicator: LedIndicator) {
    if active_transport() == Some(kind) {
        LOCK_LED_STATES.store(indicator.into_bits(), Ordering::Relaxed);
        publish_event(LedIndicatorEvent::new(indicator));
    }
}

pub(crate) async fn run_led_reader<R: HidReaderTrait<ReportType = LedIndicator>>(
    reader: &mut R,
    kind: ConnectionType,
) -> ! {
    loop {
        match reader.read_report().await {
            Ok(led_indicator) => {
                info!("Got led indicator");
                set_host_led_indicator(kind, led_indicator);
            }
            Err(e) => {
                debug!("Read HID LED indicator error: {:?}", e);
                embassy_time::Timer::after_millis(1000).await;
            }
        }
    }
}

/// Latest status of one split peripheral. Kept here so host services can read it at any
/// time, even if no host was connected when it changed. Peripherals that don't report
/// battery stay `Unavailable`.
#[cfg(feature = "split")]
#[derive(Copy, Clone, PartialEq, Eq)]
struct PeripheralSlot {
    connected: bool,
    battery: BatteryStatus,
}

#[cfg(feature = "split")]
static PERIPHERAL_SLOTS: Mutex<RawMutex, Cell<[PeripheralSlot; crate::NUM_SPLIT_PERIPHERALS]>> = Mutex::new(Cell::new(
    [PeripheralSlot {
        connected: false,
        battery: BatteryStatus::Unavailable,
    }; crate::NUM_SPLIT_PERIPHERALS],
));

#[cfg(feature = "split")]
fn update_peripheral_slot(id: usize, f: impl FnOnce(&mut PeripheralSlot)) -> bool {
    PERIPHERAL_SLOTS.lock(|slots| {
        let mut all = slots.get();
        let Some(slot) = all.get_mut(id) else {
            return false;
        };
        let prev = *slot;
        f(slot);
        if *slot == prev {
            return false;
        }
        slots.set(all);
        true
    })
}

/// Latch peripheral `id`'s connected state and broadcast the change.
#[cfg(feature = "split")]
pub(crate) fn set_peripheral_connected(id: usize, connected: bool) {
    if update_peripheral_slot(id, |s| s.connected = connected) {
        publish_event(PeripheralConnectedEvent { id, connected });
    }
}

/// Latch peripheral `id`'s battery status and broadcast the change.
#[cfg(feature = "split")]
pub(crate) fn set_peripheral_battery(id: usize, battery: BatteryStatus) {
    if update_peripheral_slot(id, |s| s.battery = battery) {
        publish_event(PeripheralBatteryEvent {
            id,
            state: BatteryStatusEvent(battery),
        });
    }
}

/// Latest battery status reported by peripheral `id`.
#[cfg(feature = "split")]
pub(crate) fn current_peripheral_battery_status(id: usize) -> Option<BatteryStatus> {
    PERIPHERAL_SLOTS.lock(|slots| slots.get().get(id).map(|slot| slot.battery))
}

/// Latest snapshot for peripheral `id`, or `None` when `id` is out of range.
#[cfg(all(feature = "split", feature = "rynk"))]
pub(crate) fn current_peripheral_status(id: usize) -> Option<PeripheralStatus> {
    PERIPHERAL_SLOTS.lock(|slots| {
        slots.get().get(id).map(|s| PeripheralStatus {
            connected: s.connected,
            battery: s.battery,
        })
    })
}

#[cfg(test)]
mod tests {
    use std::sync::{Mutex, OnceLock};

    use embassy_futures::select::{Either, select};
    use embassy_sync::pubsub::DynSubscriber;
    use embassy_time::{Duration, Timer};
    #[cfg(feature = "_ble")]
    use rmk_types::ble::{BleState, BleStatus};

    use super::{ConnectionType, UsbState, set_preferred_connection, set_usb_state};
    #[cfg(feature = "_ble")]
    use super::{select_ble_profile, set_ble_bonded, set_ble_state};
    use crate::event::{ConnectionStatusChangeEvent, EventSubscriber, SubscribableEvent};
    #[cfg(not(feature = "_no_usb"))]
    use crate::hid::MouseReport;
    use crate::hid::{KeyboardReport, Report};
    use crate::test_support::test_block_on as block_on;

    fn state_test_lock() -> &'static Mutex<()> {
        static LOCK: OnceLock<Mutex<()>> = OnceLock::new();
        LOCK.get_or_init(|| Mutex::new(()))
    }

    fn reset_state() {
        crate::test_support::reset_connection_status();
        #[cfg(not(feature = "_no_usb"))]
        crate::channel::USB_REPORT_CHANNEL.clear();
        #[cfg(feature = "_ble")]
        crate::channel::BLE_REPORT_CHANNEL.clear();
    }

    fn pressed_keyboard_report() -> Report {
        Report::KeyboardReport(KeyboardReport {
            modifier: 0x02,
            reserved: 0,
            leds: 0,
            keycodes: [4, 0, 0, 0, 0, 0],
        })
    }

    fn assert_all_released(sub: &mut DynSubscriber<'_, Report>) {
        assert!(matches!(sub.try_next_message_pure(), Some(Report::KeyboardReport(r))
            if r.modifier == 0 && r.reserved == 0 && r.leds == 0 && r.keycodes == [0; 6]));
        assert!(matches!(sub.try_next_message_pure(), Some(Report::MouseReport(r))
            if r.buttons == 0 && r.x == 0 && r.y == 0 && r.wheel == 0 && r.pan == 0));
        assert!(matches!(sub.try_next_message_pure(), Some(Report::MediaKeyboardReport(r)) if r.usage_id == 0));
        assert!(matches!(sub.try_next_message_pure(), Some(Report::SystemControlReport(r)) if r.usage_id == 0));
        #[cfg(feature = "steno")]
        assert!(matches!(sub.try_next_message_pure(), Some(Report::StenoReport(r)) if r.keys == [0; 8]));
        assert!(sub.try_next_message_pure().is_none());
    }

    #[test]
    fn preferred_transport_change_publishes_status_event() {
        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        let mut sub = ConnectionStatusChangeEvent::subscriber();

        set_preferred_connection(ConnectionType::Ble);

        let event = block_on(sub.next_event());
        assert_eq!(event.0.preferred, ConnectionType::Ble);
    }

    #[test]
    fn usb_state_change_publishes_status_event() {
        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        let mut sub = ConnectionStatusChangeEvent::subscriber();

        set_usb_state(UsbState::Configured);

        let event = block_on(sub.next_event());
        assert_eq!(event.0.usb, UsbState::Configured);
    }

    #[test]
    fn unchanged_status_does_not_publish_event() {
        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        let mut sub = ConnectionStatusChangeEvent::subscriber();

        // Re-setting the same value should not publish.
        set_usb_state(UsbState::Configured);

        match block_on(select(Timer::after(Duration::from_millis(1)), sub.next_event())) {
            Either::First(_) => {}
            Either::Second(event) => panic!("unexpected status change event: {:?}", event),
        }
    }

    #[cfg(feature = "_ble")]
    #[test]
    fn each_profile_update_publishes_a_status_event() {
        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        let mut sub = ConnectionStatusChangeEvent::subscriber();

        for profile in [1, 2] {
            select_ble_profile(profile);
        }

        for profile in [1, 2] {
            assert_eq!(block_on(sub.next_event()).0.selected, profile);
        }
    }

    #[cfg(feature = "_ble")]
    #[test]
    fn profile_update_changes_only_its_entry_and_keeps_the_route() {
        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_preferred_connection(ConnectionType::Ble);
        set_ble_state(0, BleState::Connected);
        let mut sub = crate::channel::BLE_REPORT_CHANNEL.subscriber().unwrap();
        crate::channel::BLE_REPORT_CHANNEL
            .immediate_publisher()
            .try_publish(pressed_keyboard_report())
            .unwrap();

        set_ble_state(1, BleState::Connected);
        set_ble_bonded(1, true);

        let status = super::current_connection_status();
        assert_eq!(
            status.ble[1],
            BleStatus {
                state: BleState::Connected,
                bonded: true
            }
        );
        assert_eq!(
            status.selected_profile(),
            BleStatus {
                state: BleState::Connected,
                bonded: false
            }
        );
        assert!(matches!(sub.try_next_message_pure(), Some(Report::KeyboardReport(r)) if r.modifier == 0x02));
    }

    #[cfg(not(feature = "_no_usb"))]
    #[test]
    fn flipping_away_from_active_clears_stale_reports_and_queues_all_up() {
        use crate::channel::USB_REPORT_CHANNEL;

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        assert_eq!(super::active_transport(), Some(ConnectionType::Usb));
        let mut sub = USB_REPORT_CHANNEL.dyn_subscriber().unwrap();

        for report in [
            pressed_keyboard_report(),
            Report::MouseReport(MouseReport {
                buttons: 1,
                ..Default::default()
            }),
            Report::MediaKeyboardReport(usbd_hid::descriptor::MediaKeyboardReport { usage_id: 0xE9 }),
        ] {
            USB_REPORT_CHANNEL.immediate_publisher().try_publish(report).unwrap();
        }

        set_usb_state(UsbState::Disabled);
        assert!(super::active_transport().is_none());
        assert_all_released(&mut sub);
    }

    #[cfg(not(feature = "_no_usb"))]
    #[test]
    fn blocked_send_drops_report_after_transport_change() {
        use embassy_futures::join::join;

        use super::send_hid_report;
        use crate::channel::USB_REPORT_CHANNEL;

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        let mut sub = USB_REPORT_CHANNEL.dyn_subscriber().unwrap();

        for _ in 0..crate::REPORT_CHANNEL_SIZE {
            USB_REPORT_CHANNEL
                .immediate_publisher()
                .try_publish(pressed_keyboard_report())
                .expect("channel should have capacity while filling");
        }

        block_on(join(
            send_hid_report(Report::KeyboardReport(KeyboardReport::default())),
            async {
                Timer::after(Duration::from_millis(1)).await;
                set_usb_state(UsbState::Disabled);
            },
        ));

        assert_all_released(&mut sub);
    }

    /// Switching between two connected profiles keeps BLE active, so the profile must cancel the send too.
    #[cfg(feature = "_ble")]
    #[test]
    fn blocked_send_drops_report_after_profile_switch() {
        use embassy_futures::join::join;

        use super::send_hid_report;
        use crate::channel::BLE_REPORT_CHANNEL;

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_ble_state(0, BleState::Connected);
        set_ble_state(1, BleState::Connected);
        let mut sub = BLE_REPORT_CHANNEL.subscriber().unwrap();

        for _ in 0..crate::REPORT_CHANNEL_SIZE {
            BLE_REPORT_CHANNEL
                .immediate_publisher()
                .try_publish(pressed_keyboard_report())
                .expect("channel should have capacity while filling");
        }

        block_on(join(send_hid_report(pressed_keyboard_report()), async {
            Timer::after(Duration::from_millis(1)).await;
            // What `ProfileManager::switch_profile` does.
            select_ble_profile(1);
            BLE_REPORT_CHANNEL.clear();
        }));

        assert!(sub.try_next_message_pure().is_none());
    }

    #[cfg(all(not(feature = "_no_usb"), feature = "_ble"))]
    #[test]
    fn usb_preference_flip_releases_previous_ble_transport() {
        use crate::channel::BLE_REPORT_CHANNEL;

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_preferred_connection(ConnectionType::Usb);
        set_ble_state(0, BleState::Connected);
        assert_eq!(super::active_transport(), Some(ConnectionType::Ble));
        let mut sub = BLE_REPORT_CHANNEL.dyn_subscriber().unwrap();

        BLE_REPORT_CHANNEL
            .immediate_publisher()
            .try_publish(pressed_keyboard_report())
            .expect("BLE report channel should have capacity for sentinel");

        set_usb_state(UsbState::Configured);
        assert_eq!(super::active_transport(), Some(ConnectionType::Usb));
        assert_all_released(&mut sub);
    }

    #[cfg(not(feature = "_no_usb"))]
    #[test]
    fn blocked_send_enqueues_when_transport_stays_active() {
        use embassy_futures::join::join;

        use super::send_hid_report;
        use crate::channel::USB_REPORT_CHANNEL;

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        let mut sub = USB_REPORT_CHANNEL.subscriber().unwrap();

        for _ in 0..crate::REPORT_CHANNEL_SIZE {
            USB_REPORT_CHANNEL
                .immediate_publisher()
                .try_publish(Report::KeyboardReport(KeyboardReport::default()))
                .expect("channel should have capacity while filling");
        }

        block_on(join(
            send_hid_report(Report::KeyboardReport(KeyboardReport::default())),
            async {
                Timer::after(Duration::from_millis(1)).await;
                let _ = sub.try_next_message_pure();
            },
        ));

        assert_eq!(USB_REPORT_CHANNEL.len(), crate::REPORT_CHANNEL_SIZE);
    }

    #[cfg(not(feature = "_no_usb"))]
    #[test]
    fn concurrent_blocked_sends_keep_distinct_wakers_without_spinning() {
        use core::future::Future;
        use core::pin::pin;
        use core::task::{Context, Poll, Waker};
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};
        use std::task::Wake;

        use super::send_hid_report;
        use crate::channel::USB_REPORT_CHANNEL;

        struct CountingWaker(AtomicUsize);
        impl Wake for CountingWaker {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
            fn wake_by_ref(self: &Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        let mut sub = USB_REPORT_CHANNEL.subscriber().unwrap();

        for _ in 0..crate::REPORT_CHANNEL_SIZE {
            USB_REPORT_CHANNEL
                .immediate_publisher()
                .try_publish(pressed_keyboard_report())
                .unwrap();
        }

        let wakes_a = Arc::new(CountingWaker(AtomicUsize::new(0)));
        let wakes_b = Arc::new(CountingWaker(AtomicUsize::new(0)));
        let waker_a = Waker::from(Arc::clone(&wakes_a));
        let waker_b = Waker::from(Arc::clone(&wakes_b));
        let mut cx_a = Context::from_waker(&waker_a);
        let mut cx_b = Context::from_waker(&waker_b);

        let mut send_a = pin!(send_hid_report(pressed_keyboard_report()));
        let mut send_b = pin!(send_hid_report(pressed_keyboard_report()));

        assert!(send_a.as_mut().poll(&mut cx_a).is_pending());
        assert!(send_b.as_mut().poll(&mut cx_b).is_pending());
        // Registering the second sender must not wake the first.
        assert_eq!(wakes_a.0.load(Ordering::Relaxed), 0);
        assert_eq!(wakes_b.0.load(Ordering::Relaxed), 0);

        // Draining one slot wakes blocked senders so they can make progress.
        assert!(sub.try_next_message_pure().is_some());
        assert_eq!(wakes_a.0.load(Ordering::Relaxed), 1);
        assert_eq!(wakes_b.0.load(Ordering::Relaxed), 1);
        assert!(matches!(send_a.as_mut().poll(&mut cx_a), Poll::Ready(())));
    }

    #[cfg(not(feature = "_no_usb"))]
    #[test]
    fn exhausted_publisher_slots_drop_incoming_report_without_evicting_queued() {
        use super::send_hid_report;
        use crate::channel::{REPORT_CHANNEL_PUBS, USB_REPORT_CHANNEL};

        let _guard = state_test_lock().lock().unwrap();
        reset_state();
        set_usb_state(UsbState::Configured);
        let mut sub = USB_REPORT_CHANNEL.subscriber().unwrap();

        for i in 0..crate::REPORT_CHANNEL_SIZE {
            USB_REPORT_CHANNEL
                .immediate_publisher()
                .try_publish(Report::KeyboardReport(KeyboardReport {
                    modifier: i as u8,
                    ..Default::default()
                }))
                .unwrap();
        }

        // Hold every publisher slot so the next send hits the exhaustion fallback.
        let _publishers: Vec<_> = (0..REPORT_CHANNEL_PUBS)
            .map(|_| USB_REPORT_CHANNEL.publisher().unwrap())
            .collect();

        block_on(send_hid_report(Report::KeyboardReport(KeyboardReport {
            modifier: 0xFF,
            ..Default::default()
        })));

        // Every queued report must remain intact in FIFO order and the incoming 0xFF report dropped.
        assert_eq!(USB_REPORT_CHANNEL.len(), crate::REPORT_CHANNEL_SIZE);
        for i in 0..crate::REPORT_CHANNEL_SIZE {
            assert!(matches!(
                sub.try_next_message_pure(),
                Some(Report::KeyboardReport(r)) if r.modifier == i as u8
            ));
        }
        assert!(sub.try_next_message_pure().is_none());
    }
}
