#![no_std]
#![no_main]

mod vial;
#[macro_use]
mod macros;
mod keymap;

use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::gpio::{Input, Output};
use embassy_nrf::interrupt::{self, InterruptExt};
use embassy_nrf::mode::Async;
use embassy_nrf::peripherals::{RNG, SAADC, USBD};
use embassy_nrf::saadc::{self, AnyInput, Input as _, Saadc};
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
use embassy_nrf::{Peri, bind_interrupts, rng, usb};
use keymap::{COL, NUM_ENCODER, NUM_LAYER, ROW};
use nrf_mpsl::Flash;
use nrf_sdc::mpsl::MultiprotocolServiceLayer;
use nrf_sdc::{self as sdc, mpsl};
use panic_probe as _;
use rmk::ble::{BleTransport, SDC_PACKET_SIZE, SDC_RX_BUFFERS, SDC_TX_BUFFERS};
use rmk::config::{
    BehaviorConfig, BleBatteryConfig, DeviceConfig, PositionalConfig, RmkConfig, StorageConfig, VialConfig,
};
use rmk::core_traits::Runnable;
use rmk::debounce::default_debouncer::DefaultDebouncer;
use rmk::event::*;
use rmk::host::HostService;
use rmk::input_device::adc::{AnalogEventType, NrfAdc};
use rmk::input_device::battery::{BatteryProcessor, ChargingStateReader};
use rmk::input_device::rotary_encoder::{ResolutionPhase, RotaryEncoder};
use rmk::keyboard::Keyboard;
use rmk::keymap::KeyMap;
use rmk::macros::processor;
use rmk::matrix::Matrix;
use rmk::processor::builtin::led_indicator::KeyboardIndicatorProcessor;
use rmk::processor::builtin::wpm::WpmProcessor;
use rmk::split::PeripheralMatrixConfig;
use rmk::storage::Storage;
use rmk::usb::UsbTransport;
use rmk::watchdog::{Nrf52Watchdog, WatchdogRunner};
use rmk::{KeymapData, initialize_keymap_and_storage};
use static_cell::{ConstStaticCell, StaticCell};
use vial::{VIAL_KEYBOARD_DEF, VIAL_KEYBOARD_ID};

bind_interrupts!(struct Irqs {
    GPIOTE => embassy_nrf::gpio::InterruptHandler<embassy_nrf::peripherals::P0_02>,
        embassy_nrf::gpio::InterruptHandler<embassy_nrf::peripherals::P0_29>,
        embassy_nrf::gpio::InterruptHandler<embassy_nrf::peripherals::P0_30>,
        embassy_nrf::gpio::InterruptHandler<embassy_nrf::peripherals::P0_31>,
        embassy_nrf::gpio::InterruptHandler<embassy_nrf::peripherals::P1_04>,
        embassy_nrf::gpio::InterruptHandler<embassy_nrf::peripherals::P1_06>;
    USBD => usb::InterruptHandler<USBD>;
    SAADC => saadc::InterruptHandler;
    RNG => rng::InterruptHandler<RNG>;
    EGU0_SWI0 => nrf_sdc::mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => nrf_sdc::mpsl::ClockInterruptHandler, usb::vbus_detect::InterruptHandler;
    RADIO => nrf_sdc::mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_sdc::mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_sdc::mpsl::HighPrioInterruptHandler;
});

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

// Peripheral battery monitor controller
// This controller subscribes to PeripheralBatteryEvent events
// and logs the battery level of each peripheral
#[processor(subscribe = [PeripheralBatteryEvent, BatteryStatusEvent, LayerChangeEvent])]
struct PeripheralBatteryMonitor {}

impl PeripheralBatteryMonitor {
    async fn on_peripheral_battery_event(&mut self, event: PeripheralBatteryEvent) {
        info!("Peripheral {} battery status: {:?}", event.id, event);
    }
    async fn on_battery_status_event(&mut self, event: BatteryStatusEvent) {
        info!("Central battery status: {:?}", event);
    }
    async fn on_layer_change_event(&mut self, event: LayerChangeEvent) {
        info!("Layer changed to: {}", event.0);
    }
}

fn build_sdc<'d, const N: usize>(
    p: nrf_sdc::Peripherals<'d>,
    rng: &'d mut rng::Rng<Async>,
    mpsl: &'d MultiprotocolServiceLayer,
    mem: &'d mut sdc::Mem<N>,
) -> Result<nrf_sdc::SoftdeviceController<'d>, nrf_sdc::Error> {
    sdc::Builder::new()?
        .support_central()
        .support_adv()
        .support_peripheral()
        .support_dle_peripheral()
        .support_dle_central()
        .support_phy_update_central()
        .support_phy_update_peripheral()
        .support_le_2m_phy()
        .central_count(1)?
        .peripheral_count(rmk::ble::NUM_HOST_LINKS as u8)?
        .buffer_cfg(
            SDC_PACKET_SIZE as u16,
            SDC_PACKET_SIZE as u16,
            SDC_TX_BUFFERS,
            SDC_RX_BUFFERS,
        )?
        .build(p, rng, mpsl, mem)
}

/// Initializes the SAADC peripheral in single-ended mode on the given pin.
fn init_adc(adc_pin: AnyInput, adc: Peri<'static, SAADC>) -> Saadc<'static, 1> {
    // Then we initialize the ADC. We are only using one channel in this example.
    let config = saadc::Config::default();
    let channel_cfg = saadc::ChannelConfig::single_ended(adc_pin.degrade_saadc());
    interrupt::SAADC.set_priority(interrupt::Priority::P3);

    saadc::Saadc::new(adc, Irqs, config, [channel_cfg])
}

fn ble_addr() -> [u8; 6] {
    let ficr = embassy_nrf::pac::FICR;
    let high = u64::from(ficr.deviceid(1).read());
    let addr = high << 32 | u64::from(ficr.deviceid(0).read());
    let addr = addr | 0x0000_c000_0000_0000;
    unwrap!(addr.to_le_bytes()[..6].try_into())
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    info!("Hello RMK BLE!");
    // Initialize the peripherals and nrf-sdc controller
    let mut nrf_config = embassy_nrf::config::Config::default();
    nrf_config.dcdc.reg0_voltage = Some(embassy_nrf::config::Reg0Voltage::_3V3);
    nrf_config.dcdc.reg0 = true;
    nrf_config.dcdc.reg1 = true;
    let p = embassy_nrf::init(nrf_config);
    let mpsl_p = mpsl::Peripherals::new(p.RTC0, p.TIMER0, p.TEMP, p.PPI_CH19, p.PPI_CH30, p.PPI_CH31);
    let lfclk_cfg = mpsl::raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl::raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_CTIV as u8,
        rc_temp_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_TEMP_CTIV as u8,

        accuracy_ppm: 500,
        skip_wait_lfclk_started: mpsl::raw::MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED != 0,
    };
    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    static SESSION_MEM: StaticCell<mpsl::SessionMem<1>> = StaticCell::new();
    let mpsl = MPSL.init(unwrap!(mpsl::MultiprotocolServiceLayer::with_timeslots(
        mpsl_p,
        Irqs,
        lfclk_cfg,
        SESSION_MEM.init(mpsl::SessionMem::new())
    )));
    spawner.spawn(mpsl_task(&*mpsl).unwrap());
    let sdc_p = sdc::Peripherals::new(
        p.PPI_CH17, p.PPI_CH18, p.PPI_CH20, p.PPI_CH21, p.PPI_CH22, p.PPI_CH23, p.PPI_CH24, p.PPI_CH25, p.PPI_CH26,
        p.PPI_CH27, p.PPI_CH28, p.PPI_CH29,
    );
    let mut rng = rng::Rng::new(p.RNG, Irqs);
    let mut sdc_mem = sdc::Mem::<
        {
            rmk::ble::calculate_sdc_memory_size(
                1,
                rmk::ble::NUM_HOST_LINKS,
                SDC_PACKET_SIZE,
                SDC_TX_BUFFERS,
                SDC_RX_BUFFERS,
            )
        },
    >::new();
    let sdc = unwrap!(build_sdc(sdc_p, &mut rng, mpsl, &mut sdc_mem));

    // Initialize usb driver
    let driver = Driver::new(p.USBD, Irqs, HardwareVbusDetect::new(Irqs));

    // Initialize flash
    let flash = Flash::take(mpsl, p.NVMC);

    // Initialize IO Pins
    let (row_pins, col_pins) = config_matrix_pins_nrf!(peripherals: p, input: [P0_30, P0_31, P0_29, P0_02], output:  [P0_28, P0_03, P1_10, P1_11, P1_13, P0_09, P0_10]);

    // Initialize the ADC.
    // We are only using one channel for detecting battery level
    let adc_pin = p.P0_05.degrade_saadc();
    let is_charging_pin = Input::new(p.P0_07, embassy_nrf::gpio::Pull::Up);
    let saadc = init_adc(adc_pin, p.SAADC);
    // Wait for ADC calibration.
    saadc.calibrate().await;

    // Keyboard config
    let keyboard_device_config = DeviceConfig {
        vid: 0x4c4b,
        pid: 0x4643,
        manufacturer: "Haobo",
        product_name: "RMK Keyboard",
        ..DeviceConfig::default()
    };
    let vial_config = VialConfig::new(VIAL_KEYBOARD_ID, VIAL_KEYBOARD_DEF, &[(0, 0), (1, 1)]);
    let ble_battery_config = BleBatteryConfig::default();
    let storage_config = StorageConfig {
        start_addr: 0xA0000,
        num_sectors: 6,
        ..Default::default()
    };
    let rmk_config = RmkConfig {
        device_config: keyboard_device_config,
        vial_config,
        ble_battery_config,
        storage_config,
    };

    // Initialize the storage and keymap.
    // The keymap is borrowed by runners in other tasks, so it and the data it borrows live in statics.
    static KEYMAP_DATA: ConstStaticCell<KeymapData<ROW, COL, NUM_LAYER, NUM_ENCODER>> = ConstStaticCell::new(
        KeymapData::new_with_encoder(keymap::get_default_keymap(), keymap::get_default_encoder_map()),
    );
    static BEHAVIOR_CONFIG: StaticCell<BehaviorConfig> = StaticCell::new();
    static KEY_CONFIG: StaticCell<PositionalConfig<ROW, COL>> = StaticCell::new();
    static KEYMAP: StaticCell<KeyMap<'static>> = StaticCell::new();
    let mut behavior_config = BehaviorConfig::default();
    behavior_config.morse.enable_flow_tap = true;
    let (keymap, storage) = initialize_keymap_and_storage(
        KEYMAP_DATA.take(),
        flash,
        &storage_config,
        BEHAVIOR_CONFIG.init(behavior_config),
        KEY_CONFIG.init(PositionalConfig::default()),
    )
    .await;
    let keymap: &'static KeyMap<'static> = KEYMAP.init(keymap);
    static HOST_SERVICE: StaticCell<HostService<'static>> = StaticCell::new();
    let host_service: &'static HostService<'static> = HOST_SERVICE.init(HostService::new(keymap, &rmk_config));

    let pin_a = Input::new_async(p.P1_06, Irqs, embassy_nrf::gpio::Pull::None);
    let pin_b = Input::new_async(p.P1_04, Irqs, embassy_nrf::gpio::Pull::None);
    let encoder = RotaryEncoder::with_resolution(pin_a, pin_b, 4, true, 0);

    // Initialize the matrix and keyboard
    let debouncer = DefaultDebouncer::new();
    let matrix = Matrix::<_, _, _, 4, 7, true>::new(row_pins, col_pins, debouncer);
    let keyboard = Keyboard::new(keymap);

    // Initialize the encoder processor
    let adc_device = NrfAdc::new(
        saadc,
        [AnalogEventType::Battery],
        [0],
        embassy_time::Duration::from_secs(12),
        None,
    );
    let batt_proc = const { BatteryProcessor::new(2000, 2806) };
    let charging = ChargingStateReader::new(is_charging_pin, true);

    // Initialize the controllers
    let capslock_led = KeyboardIndicatorProcessor::new(
        Output::new(
            p.P0_00,
            embassy_nrf::gpio::Level::Low,
            embassy_nrf::gpio::OutputDrive::Standard,
        ),
        false,
        rmk::types::led_indicator::LedIndicatorType::CapsLock,
    );

    let usb_transport = UsbTransport::new(driver, rmk_config.device_config.clone()).with_host_service(host_service);
    // The other half: 4x7 at row offset 4 (keymap rows 4..8).
    let mut ble_transport = BleTransport::new(
        sdc,
        ble_addr(),
        rmk_config,
        [PeripheralMatrixConfig {
            rows: 4,
            cols: 7,
            row_offset: 4,
            col_offset: 0,
        }],
    )
    .with_host_service(host_service);
    // Spawn every runner but the BLE transport into its own task
    rmk::spawn_runners!(
        spawner,
        matrix: Matrix<Input<'static, Async>, Output<'static>, DefaultDebouncer<4, 7>, 4, 7, true>,
        encoder: RotaryEncoder<Input<'static, Async>, Input<'static, Async>, ResolutionPhase>,
        adc_device: NrfAdc<'static, 1, 1>,
        storage: Storage<Flash<'static>>,
        usb_transport: UsbTransport<'static, Driver<'static, HardwareVbusDetect>, HostService<'static>>,
        wpm: WpmProcessor = WpmProcessor::new(),
        batt_proc: BatteryProcessor,
        charging: ChargingStateReader<Input<'static>>,
        keyboard: Keyboard<'static>,
        capslock_led: KeyboardIndicatorProcessor<Output<'static>>,
        peripheral_battery_monitor: PeripheralBatteryMonitor = PeripheralBatteryMonitor {},
        watchdog: WatchdogRunner<Nrf52Watchdog> = Nrf52Watchdog::default_runner(p.WDT),
    );

    // The BLE transport, which also links to the peripheral, runs here instead of in its own task: its future is the
    // largest, so it shares `main`'s RAM with the init code above, and it can borrow the controller's locals, whose
    // types would be long to name.
    ble_transport.run().await;
}
