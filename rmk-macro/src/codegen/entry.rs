use proc_macro2::TokenStream as TokenStream2;
use quote::{format_ident, quote};
use rmk_config::SplitConnection;
use rmk_config::resolved::hardware::{
    BoardConfig, ChipModel, CommunicationConfig, MatrixConfig, MatrixType,
};
use rmk_config::resolved::{Behavior, Hardware, Host};
use syn::ItemMod;

use super::override_helper::Overwritten;
use crate::codegen::chip::comm::{has_usb_override, nrf52_usb_driver_type};
use crate::codegen::chip::flash::expand_dfu_interface;
use crate::codegen::chip::gpio::{get_input_pin_type, get_output_pin_type};
use crate::codegen::feature::{get_rmk_features, is_feature_enabled};
use crate::codegen::orchestrator::get_debouncer_type;

fn find_entry_override(item_mod: &ItemMod) -> Option<&syn::ItemFn> {
    item_mod.content.as_ref()?.1.iter().find_map(|item| {
        if let syn::Item::Fn(item_fn) = item
            && let Some(Ok(Overwritten::Entry)) = super::override_helper::find_overwritten(item_fn)
        {
            return Some(item_fn);
        }
        None
    })
}

pub(crate) fn has_entry_override(item_mod: &ItemMod) -> bool {
    find_entry_override(item_mod).is_some()
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn expand_rmk_entry(
    hardware: &Hardware,
    host: &Host,
    behavior: &Behavior,
    item_mod: &ItemMod,
    devices: Vec<TokenStream2>,
    processors: Vec<TokenStream2>,
    registered_processor_spawns: Vec<TokenStream2>,
    registered_processors: Vec<TokenStream2>,
    watchdog_task: Option<TokenStream2>,
) -> TokenStream2 {
    // If there is a function with `#[Override(entry)]`, override the entry
    if let Some(item_fn) = find_entry_override(item_mod) {
        let content = &item_fn.block.stmts;
        return quote! { #(#content)* };
    }
    rmk_entry_select(
        hardware,
        host,
        behavior,
        has_usb_override(item_mod),
        devices,
        processors,
        registered_processor_spawns,
        registered_processors,
        watchdog_task,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn rmk_entry_select(
    hardware: &Hardware,
    host: &Host,
    behavior: &Behavior,
    usb_overridden: bool,
    devices: Vec<TokenStream2>,
    processors: Vec<TokenStream2>,
    registered_processor_spawns: Vec<TokenStream2>,
    registered_processors: Vec<TokenStream2>,
    watchdog_task: Option<TokenStream2>,
) -> TokenStream2 {
    let auto_mouse_layer_enabled = !behavior.auto_mouse_layer.is_empty();
    let auto_mouse_layer_prelude = auto_mouse_layer_enabled.then(|| {
        quote! {
            let mut auto_mouse_layer = ::rmk::AutoMouseLayerRunner::new(&keymap);
        }
    });
    // When `[rmk].use_tasks = true`, each runner that has a nameable `'static` type runs in its
    // own task, so a wake polls only the runner it's for instead of every runner in `main`'s join.
    let spawn = hardware.use_tasks;
    let mut spawned = Vec::new();
    let mut devs = devices;
    let async_matrix = is_feature_enabled(&get_rmk_features(), "async_matrix");
    let matrix_type = match &hardware.board {
        BoardConfig::UniBody(unibody) => matrix_runner_type(
            spawn,
            &hardware.chip,
            &unibody.matrix,
            async_matrix,
            quote! { ROW },
            quote! { COL },
            quote! { 0 },
            quote! { 0 },
        ),
        BoardConfig::Split(split) => {
            let central = &split.central;
            let rows = central.rows;
            let cols = central.cols;
            let row_offset = central.row_offset;
            let col_offset = central.col_offset;
            matrix_runner_type(
                spawn,
                &hardware.chip,
                &central.matrix,
                async_matrix,
                quote! { #rows },
                quote! { #cols },
                quote! { #row_offset },
                quote! { #col_offset },
            )
        }
    };
    match matrix_type {
        Some(ty) => spawned.push(spawn_runner(
            &format_ident!("matrix"),
            ty,
            quote! { matrix },
        )),
        None => devs.push(quote! { matrix }),
    }
    if hardware.storage.is_some() {
        match storage_runner_type(hardware) {
            Some(ty) => spawned.push(spawn_runner(
                &format_ident!("storage"),
                ty,
                quote! { storage },
            )),
            None => devs.push(quote! { storage }),
        }
    }
    if auto_mouse_layer_enabled {
        devs.push(quote! {auto_mouse_layer});
    }
    let mut joined_tasks = Vec::new();
    if !devs.is_empty() {
        joined_tasks.push(quote! { ::rmk::run_all!(#(#devs),*) });
    }
    if spawn {
        spawned.push(spawn_runner(
            &format_ident!("keyboard"),
            quote! { ::rmk::keyboard::Keyboard<'static> },
            quote! { keyboard },
        ));
    } else {
        joined_tasks.push(quote! { keyboard.run() });
    }
    if let Some(task) = &watchdog_task {
        if spawn {
            spawned.push(spawn_runner(
                &format_ident!("watchdog"),
                quote! { ::rmk::watchdog::WatchdogRunner<::rmk::watchdog::Nrf52Watchdog> },
                quote! { watchdog_runner },
            ));
        } else {
            joined_tasks.push(task.clone());
        }
    }
    let processors_task = if processors.is_empty() {
        quote! {}
    } else {
        quote! {
            ::rmk::run_all! (
                #(#processors),*
            )
        }
    };

    let board = &hardware.board;
    let communication = &hardware.communication;
    // A BLE split central's transport takes one matrix region per peripheral.
    let split_peripheral_matrices = match board {
        BoardConfig::Split(split) if matches!(split.connection, SplitConnection::Ble) => {
            let peripheral_matrices = split.peripheral.iter().map(|p| {
                let rows = p.rows as u8;
                let cols = p.cols as u8;
                let row_offset = p.row_offset as u8;
                let col_offset = p.col_offset as u8;
                quote! {
                    ::rmk::split::PeripheralMatrixConfig {
                        rows: #rows,
                        cols: #cols,
                        row_offset: #row_offset,
                        col_offset: #col_offset,
                    }
                }
            });
            quote! { , [#(#peripheral_matrices),*] }
        }
        _ => quote! {},
    };
    // The DFU updater task only attaches to a USB transport. Split centrals
    // seed the transport's passthrough alt slots from the peripheral count.
    let communication_uses_usb = matches!(
        communication,
        CommunicationConfig::Usb(_) | CommunicationConfig::Both(_, _)
    );
    let (dfu_interface, num_peripherals) = if cfg!(feature = "_dfu") && communication_uses_usb {
        let num_peripherals = match board {
            BoardConfig::Split(split) => split.peripheral.len(),
            BoardConfig::UniBody(_) => 0,
        };
        (expand_dfu_interface(hardware.dfu.as_ref()), num_peripherals)
    } else {
        (quote! {}, 0)
    };
    spawned.extend(registered_processor_spawns);
    let (transport_prelude, transport_tasks) = transport_setup(
        spawn,
        usb_overridden,
        host,
        communication,
        split_peripheral_matrices,
        &dfu_interface,
        num_peripherals,
    );

    let entry = match board {
        BoardConfig::Split(split_config) => {
            let mut tasks = joined_tasks;
            tasks.extend(registered_processors);
            tasks.extend(transport_tasks);
            if !processors.is_empty() {
                tasks.push(processors_task);
            }
            match split_config.connection {
                SplitConnection::Ble => {}
                SplitConnection::Serial => {
                    let central_serials = split_config
                        .central
                        .serial
                        .clone()
                        .expect("No serial defined for central");
                    split_config
                        .peripheral
                        .iter()
                        .enumerate()
                        .for_each(|(idx, p)| {
                            let row = p.rows as u8;
                            let col = p.cols as u8;
                            let row_offset = p.row_offset as u8;
                            let col_offset = p.col_offset as u8;
                            let uart_instance =
                                format_ident!(
                            "{}",
                            central_serials
                                .get(idx)
                                .expect("No or not enough serial defined for peripheral in central")
                                .instance
                                .to_lowercase()
                        );
                            let rmk_features = get_rmk_features();
                            let dfu_split_enabled = is_feature_enabled(&rmk_features, "dfu_split");
                            let policy = if dfu_split_enabled {
                                match p.update_policy {
                                    Some(rmk_config::UpdatePolicy::Force) => {
                                        quote! { ::rmk::split::central::UpdatePolicy::Force }
                                    }
                                    _ => quote! { ::rmk::split::central::UpdatePolicy::MatchHash },
                                }
                            } else {
                                quote! {}
                            };
                            tasks.push(quote! {
                                ::rmk::split::central::run_peripheral_manager(
                                    #idx,
                                    #uart_instance,
                                    ::rmk::split::PeripheralMatrixConfig {
                                        rows: #row,
                                        cols: #col,
                                        row_offset: #row_offset,
                                        col_offset: #col_offset,
                                    },
                                    #policy
                                )
                            });
                        });
                }
            }
            let joined = join_all_tasks(tasks);
            quote! {
                #transport_prelude
                #auto_mouse_layer_prelude
                #(#spawned)*
                #joined
            }
        }
        BoardConfig::UniBody(_) => rmk_entry_unibody(
            transport_prelude,
            auto_mouse_layer_prelude,
            transport_tasks,
            joined_tasks,
            spawned,
            processors_task,
            registered_processors,
        ),
    };

    quote! {
        use ::rmk::core_traits::Runnable;
        #entry
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn rmk_entry_unibody(
    transport_prelude: TokenStream2,
    auto_mouse_layer_prelude: Option<TokenStream2>,
    transport_tasks: Vec<TokenStream2>,
    leading_tasks: Vec<TokenStream2>,
    spawned: Vec<TokenStream2>,
    processors_task: TokenStream2,
    registered_processors: Vec<TokenStream2>,
) -> TokenStream2 {
    let mut tasks = leading_tasks;
    if !processors_task.is_empty() {
        tasks.push(processors_task);
    }
    tasks.extend(registered_processors);
    tasks.extend(transport_tasks);
    let joined = join_all_tasks(tasks);
    quote! {
        #transport_prelude
        #auto_mouse_layer_prelude
        #(#spawned)*
        #joined
    }
}

/// Build (`let transport = ...;` prelude, transport run tasks) for the active
/// communication config.
fn transport_setup(
    spawn: bool,
    usb_overridden: bool,
    host: &Host,
    communication: &CommunicationConfig,
    split_peripheral_matrices: TokenStream2,
    dfu_interface: &TokenStream2,
    num_peripherals: usize,
) -> (TokenStream2, Vec<TokenStream2>) {
    let wpm_prelude = quote! {
        #[allow(unused_mut)]
        let mut wpm_processor = ::rmk::processor::builtin::wpm::WpmProcessor::new();
    };
    let host_active = host.vial_enabled || host.rynk_enabled;
    // The link to the host runs in `main`: every board has one, its future is the largest, so
    // it shares RAM with the init code, and its chip-specific types need no name. With both
    // links BLE stays and USB gets its own task, unless DFU is enabled or `#[Override(usb)]`
    // supplies a custom driver type.
    let spawn_usb = spawn
        && !usb_overridden
        && matches!(communication, CommunicationConfig::Both(_, _))
        && dfu_interface.is_empty();
    let usb_host_session = host_active.then(|| quote! { , ::rmk::host::HostService<'static> });
    let (wpm_spawn, wpm_task) = if spawn {
        let task = spawn_runner(
            &format_ident!("wpm"),
            quote! { ::rmk::processor::builtin::wpm::WpmProcessor },
            quote! { wpm_processor },
        );
        (task, None)
    } else {
        (quote! {}, Some(quote! { wpm_processor.run() }))
    };
    let (usb_spawn, usb_task) = if spawn_usb {
        let driver_ty = nrf52_usb_driver_type();
        let task = spawn_runner(
            &format_ident!("usb_transport"),
            quote! { ::rmk::usb::UsbTransport<'static, #driver_ty #usb_host_session> },
            quote! { usb_transport },
        );
        (task, None)
    } else {
        (quote! {}, Some(quote! { usb_transport.run() }))
    };

    let with_host = if host_active {
        if spawn {
            quote! { .with_host_service(host_service) }
        } else {
            quote! { .with_host_service(&host_service) }
        }
    } else {
        quote! {}
    };

    let dfu_split_enabled = is_feature_enabled(&get_rmk_features(), "dfu_split");
    let usb_device_config = if matches!(communication, CommunicationConfig::Both(_, _)) {
        quote! { rmk_config.device_config.clone() }
    } else {
        quote! { rmk_config.device_config }
    };
    let dfu_split_arg =
        (dfu_split_enabled && !dfu_interface.is_empty()).then(|| quote! { , #num_peripherals });
    let usb_prelude = quote! {
        #dfu_interface
        #[allow(unused_mut)]
        let mut usb_transport = ::rmk::usb::UsbTransport::new(driver, #usb_device_config #dfu_split_arg)#with_host;
    };
    let ble_prelude = quote! {
        let mut ble_transport = ::rmk::ble::BleTransport::new(ble_controller, ble_addr, rmk_config #split_peripheral_matrices) #with_host;
    };

    // The DFU updater task runs alongside the transport it feeds.
    let dfu_task = (!dfu_interface.is_empty()).then(|| quote! { dfu_iface.run() });

    let (prelude, tasks) = match communication {
        CommunicationConfig::Usb(_) => (
            quote! {
                #wpm_prelude
                #usb_prelude
            },
            vec![usb_task, wpm_task, dfu_task],
        ),
        CommunicationConfig::Ble(_) => (
            quote! {
                #wpm_prelude
                #ble_prelude
            },
            vec![Some(quote! { ble_transport.run() }), wpm_task],
        ),
        CommunicationConfig::Both(_, _) => (
            quote! {
                #wpm_prelude
                #usb_prelude
                #ble_prelude
                #usb_spawn
            },
            vec![
                usb_task,
                dfu_task,
                Some(quote! { ble_transport.run() }),
                wpm_task,
            ],
        ),
        CommunicationConfig::None => panic!("USB and BLE are both disabled"),
    };
    (
        quote! { #prelude #wpm_spawn },
        tasks.into_iter().flatten().collect(),
    )
}

pub(crate) fn expand_tasks(tasks: Vec<TokenStream2>) -> TokenStream2 {
    let mut current_joined = quote! {};
    tasks.iter().enumerate().for_each(|(id, task)| {
        if id == 0 {
            current_joined = quote! {#task};
        } else {
            current_joined = quote! {
                ::rmk::embassy_futures::join::join(#current_joined, #task)
            };
        }
    });
    current_joined
}

pub(crate) fn join_all_tasks(tasks: Vec<TokenStream2>) -> TokenStream2 {
    if tasks.is_empty() {
        return quote! {};
    }
    let joined = expand_tasks(tasks);
    quote! {
        #joined.await;
    }
}

/// The concrete storage type when it can run in its own task, or `None` to keep it in `main`'s join.
/// Without BLE or with nRF DFU the storage flash has another type.
pub(crate) fn storage_runner_type(hardware: &Hardware) -> Option<TokenStream2> {
    (hardware.use_tasks && hardware.communication.ble_enabled() && !cfg!(feature = "dfu_nrf"))
        .then(|| quote! { ::rmk::storage::Storage<::nrf_mpsl::Flash<'static>> })
}

/// Emits a `::rmk::spawn_runners!` call for a single `'static` runner.
pub(crate) fn spawn_runner(
    name: &syn::Ident,
    ty: TokenStream2,
    value: TokenStream2,
) -> TokenStream2 {
    quote! { ::rmk::spawn_runners!(spawner, #name: #ty = #value); }
}

/// The type of a pin matrix that can run in its own task, or `None` to run it in `main`'s join.
#[allow(clippy::too_many_arguments)]
pub(crate) fn matrix_runner_type(
    spawn: bool,
    chip: &ChipModel,
    matrix: &MatrixConfig,
    async_matrix: bool,
    rows: TokenStream2,
    cols: TokenStream2,
    row_offset: TokenStream2,
    col_offset: TokenStream2,
) -> Option<TokenStream2> {
    if !spawn || !matches!(matrix.matrix_type, MatrixType::Normal) {
        return None;
    }
    let input = get_input_pin_type(chip, async_matrix);
    let output = get_output_pin_type(chip);
    let debouncer = get_debouncer_type(matrix);
    let col2row = !matrix.row2col;
    Some(quote! {
        ::rmk::matrix::Matrix<#input, #output, #debouncer<#rows, #cols>, #rows, #cols, #col2row, #row_offset, #col_offset>
    })
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use rmk_config::KeyboardTomlConfig;

    use super::*;

    #[test]
    fn keyboard_owns_sleep_management_for_each_transport() {
        for example in [
            "rp2040",
            "esp32c3_ble",
            "nrf52840_ble",
            "rp2040_split",
            "nrf52840_ble_split",
        ] {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join(format!("../examples/use_config/{example}/keyboard.toml"));
            let config = KeyboardTomlConfig::new_from_toml_path(&path);
            let entry = rmk_entry_select(
                &config.hardware().unwrap(),
                &config.host(),
                &config.behavior().unwrap(),
                false,
                Vec::new(),
                Vec::new(),
                Vec::new(),
                Vec::new(),
                None,
            );
            assert_eq!(
                entry.to_string().matches("run_sleep_manager").count(),
                0,
                "{example}"
            );
        }
    }

    #[test]
    fn use_tasks_spawns_nrf52_runners_and_keeps_ble_in_main() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../examples/use_config/nrf52840_ble/keyboard.toml");
        let config = KeyboardTomlConfig::new_from_toml_path(&path);
        let mut hardware = config.hardware().unwrap();
        hardware.use_tasks = true;
        let entry = rmk_entry_select(
            &hardware,
            &config.host(),
            &config.behavior().unwrap(),
            false,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Some(quote! { watchdog_runner.run() }),
        )
        .to_string();
        for spawned in [
            "spawn_runners ! (spawner , matrix :",
            "spawn_runners ! (spawner , storage :",
            "spawn_runners ! (spawner , keyboard :",
            "spawn_runners ! (spawner , watchdog :",
            "spawn_runners ! (spawner , usb_transport :",
            "spawn_runners ! (spawner , wpm :",
        ] {
            assert!(entry.contains(spawned), "missing `{spawned}` in:\n{entry}");
        }
        assert!(entry.contains("ble_transport . run ()"), "{entry}");
        assert!(!entry.contains("usb_transport . run ()"), "{entry}");
    }

    #[test]
    fn use_tasks_disabled_keeps_all_runners_in_main_join() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../examples/use_config/nrf52840_ble/keyboard.toml");
        let config = KeyboardTomlConfig::new_from_toml_path(&path);
        let mut hardware = config.hardware().unwrap();
        hardware.use_tasks = false;
        let entry = rmk_entry_select(
            &hardware,
            &config.host(),
            &config.behavior().unwrap(),
            false,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Some(quote! { watchdog_runner.run() }),
        )
        .to_string();
        assert!(!entry.contains("spawn_runners !"), "{entry}");
        assert!(entry.contains("keyboard . run ()"), "{entry}");
        assert!(entry.contains("usb_transport . run ()"), "{entry}");
        assert!(entry.contains("ble_transport . run ()"), "{entry}");
    }

    #[test]
    fn use_tasks_falls_back_for_direct_pin_usb_override_and_entry_override() {
        let direct_pin_path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../examples/use_config/nrf52840_ble_split_direct_pin/keyboard.toml");
        let config = KeyboardTomlConfig::new_from_toml_path(&direct_pin_path);
        let mut hardware = config.hardware().unwrap();
        hardware.use_tasks = true;
        let entry = rmk_entry_select(
            &hardware,
            &config.host(),
            &config.behavior().unwrap(),
            true,
            Vec::new(),
            Vec::new(),
            vec![quote! { ::rmk::spawn_runners!(spawner, custom: Custom = custom); }],
            Vec::new(),
            None,
        )
        .to_string();
        // Direct-pin matrix and overridden USB stay in `main`'s join.
        assert!(
            !entry.contains("spawn_runners ! (spawner , matrix :"),
            "{entry}"
        );
        assert!(entry.contains("run_all ! (matrix)"), "{entry}");
        assert!(
            !entry.contains("spawn_runners ! (spawner , usb_transport :"),
            "{entry}"
        );
        assert!(entry.contains("usb_transport . run ()"), "{entry}");
        assert!(
            entry.contains("spawn_runners ! (spawner , custom :"),
            "{entry}"
        );

        // An `#[Override(entry)]` replaces the entry and must not emit registered processor spawns.
        let item_mod: syn::ItemMod = syn::parse_quote! {
            mod keyboard {
                #[Override(entry)]
                fn run() {
                    custom_entry().await;
                }
            }
        };
        let overridden = expand_rmk_entry(
            &hardware,
            &config.host(),
            &config.behavior().unwrap(),
            &item_mod,
            Vec::new(),
            Vec::new(),
            vec![quote! { ::rmk::spawn_runners!(spawner, custom: Custom = custom); }],
            Vec::new(),
            None,
        )
        .to_string();
        assert!(
            overridden.contains("custom_entry () . await"),
            "{overridden}"
        );
        assert!(!overridden.contains("spawn_runners !"), "{overridden}");
    }

    #[test]
    fn use_tasks_keeps_devices_and_processors_joined_while_spawning_keyboard() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../examples/use_config/nrf52840_ble/keyboard.toml");
        let config = KeyboardTomlConfig::new_from_toml_path(&path);
        let mut hardware = config.hardware().unwrap();
        hardware.use_tasks = true;
        let entry = rmk_entry_select(
            &hardware,
            &config.host(),
            &config.behavior().unwrap(),
            false,
            vec![quote! { pmw3610_dev }],
            vec![quote! { pmw3610_proc }],
            Vec::new(),
            Vec::new(),
            None,
        )
        .to_string();
        assert!(
            entry.contains("spawn_runners ! (spawner , keyboard :"),
            "{entry}"
        );
        assert!(
            entry.contains("spawn_runners ! (spawner , matrix :"),
            "{entry}"
        );
        assert!(entry.contains("run_all ! (pmw3610_dev)"), "{entry}");
        assert!(entry.contains("run_all ! (pmw3610_proc)"), "{entry}");
    }

    #[test]
    fn use_tasks_keeps_storage_joined_without_ble_and_usb_joined_with_dfu() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../examples/use_config/nrf52840_ble/keyboard.toml");
        let config = KeyboardTomlConfig::new_from_toml_path(&path);
        let host = config.host();
        let behavior = config.behavior().unwrap();
        let mut hardware = config.hardware().unwrap();
        hardware.use_tasks = true;

        // USB-only nRF52 uses `Nvmc` storage rather than `nrf_mpsl::Flash`, so storage stays joined.
        let usb_info = hardware.communication.get_usb_info().unwrap();
        hardware.communication = CommunicationConfig::Usb(usb_info.clone());
        let usb_only = rmk_entry_select(
            &hardware,
            &host,
            &behavior,
            false,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            None,
        )
        .to_string();
        assert!(
            !usb_only.contains("spawn_runners ! (spawner , storage :"),
            "{usb_only}"
        );
        assert!(usb_only.contains("run_all ! (storage)"), "{usb_only}");
        assert!(usb_only.contains("usb_transport . run ()"), "{usb_only}");

        // Both + DFU interface keeps USB transport in `main`.
        let ble_cfg = config.hardware().unwrap().communication;
        let (prelude, tasks) = transport_setup(
            true,
            false,
            &host,
            &ble_cfg,
            quote! {},
            &quote! { let mut dfu_iface = (); },
            0,
        );
        let prelude_str = prelude.to_string();
        let tasks_str: String = tasks.iter().map(ToString::to_string).collect();
        assert!(
            !prelude_str.contains("spawn_runners ! (spawner , usb_transport :"),
            "{prelude_str}"
        );
        assert!(tasks_str.contains("usb_transport . run ()"), "{tasks_str}");
        assert!(tasks_str.contains("dfu_iface . run ()"), "{tasks_str}");
    }

    #[test]
    fn matrix_runner_type_handles_row2col_fast_debouncer_polling_and_offsets() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../examples/use_config/nrf52840_ble/keyboard.toml");
        let hardware = KeyboardTomlConfig::new_from_toml_path(&path)
            .hardware()
            .unwrap();
        let mut matrix = MatrixConfig::default();
        matrix.row2col = true;
        matrix.debouncer = rmk_config::DebouncerType::Fast;

        let ty = matrix_runner_type(
            true,
            &hardware.chip,
            &matrix,
            false,
            quote! { 4usize },
            quote! { 6usize },
            quote! { 2usize },
            quote! { 3usize },
        )
        .unwrap()
        .to_string();
        assert!(ty.contains("Input < 'static >"), "{ty}");
        assert!(!ty.contains("Async"), "{ty}");
        assert!(ty.contains("FastDebouncer < 4usize , 6usize >"), "{ty}");
        assert!(ty.contains(", false , 2usize , 3usize >"), "{ty}");
    }
}
