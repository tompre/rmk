//! Initialize communication boilerplate of RMK, including USB or BLE
//!

use proc_macro2::TokenStream as TokenStream2;
use quote::{ToTokens, format_ident, quote};
use rmk_config::resolved::Hardware;
use rmk_config::resolved::hardware::ChipSeries;
use syn::{ItemFn, ItemMod};

use crate::codegen::override_helper::{Overwritten, find_overwritten};

fn find_usb_override(item_mod: &ItemMod) -> Option<&ItemFn> {
    item_mod.content.as_ref()?.1.iter().find_map(|item| {
        if let syn::Item::Fn(item_fn) = item
            && let Some(Ok(Overwritten::Usb)) = find_overwritten(item_fn)
        {
            return Some(item_fn);
        }
        None
    })
}

pub(crate) fn has_usb_override(item_mod: &ItemMod) -> bool {
    find_usb_override(item_mod).is_some()
}

/// Concrete nRF52 USB driver type matching `usb_config_default`.
pub(crate) fn nrf52_usb_driver_type() -> TokenStream2 {
    quote! { ::embassy_nrf::usb::Driver<'static, ::embassy_nrf::usb::vbus_detect::HardwareVbusDetect> }
}

pub(crate) fn expand_usb_init(hardware: &Hardware, item_mod: &ItemMod) -> TokenStream2 {
    find_usb_override(item_mod)
        .map(override_usb_init)
        .unwrap_or_else(|| usb_config_default(hardware))
}

/// Default implementation of usb initialization
pub(crate) fn usb_config_default(hardware: &Hardware) -> TokenStream2 {
    if let Some(usb_info) = hardware.communication.get_usb_info() {
        let peripheral_name = format_ident!("{}", usb_info.peripheral_name);
        match hardware.chip.series {
            ChipSeries::Stm32 => {
                let dp = format_ident!("{}", usb_info.dp);
                let dm = format_ident!("{}", usb_info.dm);
                if usb_info.peripheral_name.contains("OTG") {
                    quote! {
                        static EP_OUT_BUFFER: ::static_cell::StaticCell<[u8; 1024]> = ::static_cell::StaticCell::new();
                        let mut usb_config = ::embassy_stm32::usb::Config::default();
                        usb_config.vbus_detection = false;
                        let driver = ::embassy_stm32::usb::Driver::new_fs(
                            p.#peripheral_name,
                            p.#dp,
                            p.#dm,
                            Irqs,
                            &mut EP_OUT_BUFFER.init([0; 1024])[..],
                            usb_config,
                        );
                    }
                } else {
                    quote! {
                        {
                            let _dp = ::embassy_stm32::gpio::Output::new(p.#dp.reborrow(), ::embassy_stm32::gpio::Level::Low, ::embassy_stm32::gpio::Speed::Low);
                            ::embassy_time::Timer::after_millis(10).await;
                        }
                        // Usb driver
                        let driver = ::embassy_stm32::usb::Driver::new(p.#peripheral_name, p.#dp, p.#dm, Irqs);
                    }
                }
            }
            ChipSeries::Nrf52 => quote! {
                // use hardware vbus
                let driver = ::embassy_nrf::usb::Driver::new(p.#peripheral_name, Irqs, ::embassy_nrf::usb::vbus_detect::HardwareVbusDetect::new(Irqs));
            },
            ChipSeries::Rp2040 => quote! {
                let driver = ::embassy_rp::usb::Driver::new(p.#peripheral_name, Irqs);
            },
            ChipSeries::Esp32 => {
                let usb = if hardware.chip.chip == "esp32s31" {
                    quote! { ::esp_hal::usb::otg::Usb::new_hs(p.#peripheral_name) }
                } else {
                    let dp = format_ident!("{}", usb_info.dp);
                    let dm = format_ident!("{}", usb_info.dm);
                    quote! { ::esp_hal::usb::otg::Usb::new_fs(p.#peripheral_name, p.#dp, p.#dm) }
                };
                quote! {
                    static mut EP_MEMORY: [u8; 1024] = [0; 1024];
                    let usb = #usb;
                    let usb_config = ::esp_hal::usb::otg::embassy_usb_device::Config::default();
                    let driver = ::esp_hal::usb::otg::embassy_usb_device::Driver::new(usb, unsafe { &mut *core::ptr::addr_of_mut!(EP_MEMORY) }, usb_config);
                }
            }
        }
    } else {
        quote! {}
    }
}

fn override_usb_init(item_fn: &ItemFn) -> TokenStream2 {
    let initialization = item_fn.block.to_token_stream();
    quote! {
        let driver = #initialization;
    }
}
