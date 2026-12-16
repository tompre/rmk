use proc_macro2::TokenStream;
use quote::quote;
use rmk_config::resolved::Hardware;
use syn::ItemMod;

use super::chip::gpio::convert_gpio_str_to_output_pin;
use super::entry::spawn_runner;

pub(crate) struct RegisteredProcessors {
    pub(crate) initializers: TokenStream,
    pub(crate) spawned: Vec<TokenStream>,
    pub(crate) joined: Vec<TokenStream>,
}

enum ProcessorRun {
    Spawn(TokenStream),
    Join(TokenStream),
}

/// Expand built-in and `#[register_processor]` processors from keyboard config.
///
/// Pass `spawn = false` when `#[Override(entry)]` replaces the entry so custom processors
/// keep joining and unnameable return types aren't rejected.
pub(crate) fn expand_registered_processor_init(
    hardware: &Hardware,
    item_mod: &ItemMod,
    spawn: bool,
) -> RegisteredProcessors {
    let (mut initializers, mut joined) = expand_light_indicator_processors(hardware);
    let mut spawned = Vec::new();

    if cfg!(feature = "_dfu") {
        create_dfu_led_processor(hardware, &mut initializers, &mut joined);
    }

    // Custom processors declared in the module.
    if let Some((_, items)) = &item_mod.content {
        for item in items {
            let syn::Item::Fn(item_fn) = item else {
                continue;
            };
            let Some(attr) = item_fn
                .attrs
                .iter()
                .find(|a| a.path().is_ident("register_processor"))
            else {
                continue;
            };

            match expand_custom_processor(item_fn, attr, spawn) {
                Ok((custom_init, ProcessorRun::Spawn(spawn_block))) => {
                    initializers.extend(custom_init);
                    spawned.push(spawn_block);
                }
                Ok((custom_init, ProcessorRun::Join(executor))) => {
                    initializers.extend(custom_init);
                    joined.push(executor);
                }
                Err(err) => initializers.extend(err.to_compile_error()),
            }
        }
    }

    RegisteredProcessors {
        initializers,
        spawned,
        joined,
    }
}

fn expand_light_indicator_processors(hardware: &Hardware) -> (TokenStream, Vec<TokenStream>) {
    let chip = &hardware.chip;
    let light_config = &hardware.light;

    let mut initializers = TokenStream::new();
    let mut executors = vec![];

    for (pin_config, processor_ident, led_indicator_variant) in [
        (
            &light_config.numslock,
            quote! { numlock_processor },
            quote! { NumLock },
        ),
        (
            &light_config.scrolllock,
            quote! { scrolllock_processor },
            quote! { ScrollLock },
        ),
        (
            &light_config.capslock,
            quote! { capslock_processor },
            quote! { CapsLock },
        ),
    ] {
        if let Some(c) = pin_config {
            let p = convert_gpio_str_to_output_pin(chip, c.pin.clone(), c.low_active);
            let low_active = c.low_active;
            initializers.extend(quote! {
                let mut #processor_ident = ::rmk::processor::builtin::led_indicator::KeyboardIndicatorProcessor::new(
                    #p,
                    #low_active,
                    ::rmk::types::led_indicator::LedIndicatorType::#led_indicator_variant,
                );
            });
            executors.push(quote! { #processor_ident.run() });
        }
    }

    (initializers, executors)
}

fn create_dfu_led_processor(
    hardware: &Hardware,
    initializers: &mut TokenStream,
    executors: &mut Vec<TokenStream>,
) {
    use rmk_config::resolved::hardware::ChipSeries;
    let chip = &hardware.chip;
    if let Some(dfu) = &hardware.dfu {
        let pin_str = match &dfu.led {
            Some(c) if c.pin == "none" => return,
            Some(c) => c.pin.clone(),
            None => match chip.series {
                ChipSeries::Nrf52 => "P0_15".to_string(),
                ChipSeries::Rp2040 => "PIN_25".to_string(),
                _ => return,
            },
        };
        let p = convert_gpio_str_to_output_pin(chip, pin_str, false);
        let processor_init = quote! {
            let mut dfu_led_processor = ::rmk::processor::builtin::dfu_led::DfuLedProcessor::new(
                #p,
                false,
            );
        };
        initializers.extend(processor_init);
        executors.push(quote! { dfu_led_processor.run() });
    }
}

/// Expands a `#[register_processor]` function into its initializer and either a task spawn
/// (emitted by entry so `#[Override(entry)]` skips it) or a join future.
fn expand_custom_processor(
    fn_item: &syn::ItemFn,
    attr: &syn::Attribute,
    spawn: bool,
) -> syn::Result<(TokenStream, ProcessorRun)> {
    validate_register_processor_attr(attr)?;
    let task_name = &fn_item.sig.ident;
    let mut cfg_attrs = Vec::new();
    for attr in &fn_item.attrs {
        if let Some(gate) = cfg_gate(&attr.meta)? {
            cfg_attrs.push(quote! { #[#gate] });
        }
    }

    let content = &fn_item.block.stmts;
    let initializer = quote! {
        #(#cfg_attrs)*
        #[allow(unused_mut)]
        let mut #task_name = {
            #(#content)*
        };
    };

    if spawn && let syn::ReturnType::Type(_, ty) = &fn_item.sig.output {
        if has_unnameable_type(ty) {
            let err = syn::Error::new_spanned(
                ty,
                "#[register_processor] with `[rmk].use_tasks = true` requires a concrete `'static` return type (use `'_` for owned peripherals)",
            )
            .to_compile_error();
            let gated_err = quote! {
                #(#cfg_attrs)*
                { #err }
            };
            return Ok((gated_err, ProcessorRun::Spawn(TokenStream::new())));
        }
        // A task's argument must be `'static`; processors write `'_` for the peripherals they own.
        let ty = static_lifetimes(quote! { #ty });
        let spawned = spawn_runner(task_name, ty, quote! { #task_name });
        let spawn_block = quote! {
            #(#cfg_attrs)*
            {
                #spawned
            }
        };
        return Ok((initializer, ProcessorRun::Spawn(spawn_block)));
    }

    let executor = quote! { ::rmk::core_traits::Runnable::run(&mut #task_name) };
    let executor = if cfg_attrs.is_empty() {
        executor
    } else {
        // The disabled branch must not refer to a processor type or value that may not exist.
        quote! {{
            let __rmk_processor_task = ::core::future::pending::<()>();
            #(#cfg_attrs)*
            let __rmk_processor_task = #executor;
            __rmk_processor_task
        }}
    };

    Ok((initializer, ProcessorRun::Join(executor)))
}

/// True if `ty` contains `impl Trait`, `_`, or an elided reference lifetime that cannot appear
/// in a `static` or embassy task signature.
fn has_unnameable_type(ty: &syn::Type) -> bool {
    match ty {
        syn::Type::ImplTrait(_) | syn::Type::Infer(_) => true,
        syn::Type::Path(p) => p.path.segments.iter().any(|seg| match &seg.arguments {
            syn::PathArguments::AngleBracketed(args) => args.args.iter().any(|arg| match arg {
                syn::GenericArgument::Type(t) => has_unnameable_type(t),
                syn::GenericArgument::AssocType(assoc) => has_unnameable_type(&assoc.ty),
                _ => false,
            }),
            syn::PathArguments::Parenthesized(args) => {
                args.inputs.iter().any(|arg| has_unnameable_type(&arg.ty))
                    || matches!(&args.output, syn::ReturnType::Type(_, out) if has_unnameable_type(out))
            }
            syn::PathArguments::None => false,
        }),
        syn::Type::Reference(r) => r.lifetime.is_none() || has_unnameable_type(&r.elem),
        syn::Type::Ptr(p) => has_unnameable_type(&p.elem),
        syn::Type::Tuple(t) => t.elems.iter().any(has_unnameable_type),
        syn::Type::Array(a) => has_unnameable_type(&a.elem),
        syn::Type::Slice(s) => has_unnameable_type(&s.elem),
        syn::Type::Paren(p) => has_unnameable_type(&p.elem),
        syn::Type::Group(g) => has_unnameable_type(&g.elem),
        syn::Type::TraitObject(t) => t.bounds.iter().any(|b| {
            matches!(b, syn::TypeParamBound::Trait(tr) if tr.path.segments.iter().any(|seg| match &seg.arguments {
                syn::PathArguments::AngleBracketed(args) => args.args.iter().any(|arg| match arg {
                    syn::GenericArgument::Type(t) => has_unnameable_type(t),
                    syn::GenericArgument::AssocType(assoc) => has_unnameable_type(&assoc.ty),
                    _ => false,
                }),
                _ => false,
            }))
        }),
        _ => false,
    }
}

/// Replaces every `'_` lifetime in `tokens` with `'static`.
fn static_lifetimes(tokens: TokenStream) -> TokenStream {
    let mut out = Vec::new();
    let mut tokens = tokens.into_iter().peekable();
    while let Some(token) = tokens.next() {
        match token {
            proc_macro2::TokenTree::Punct(p)
                if p.as_char() == '\''
                    && matches!(tokens.peek(), Some(proc_macro2::TokenTree::Ident(i)) if i == "_") =>
            {
                tokens.next();
                out.extend(quote! { 'static });
            }
            proc_macro2::TokenTree::Group(g) => {
                let mut group =
                    proc_macro2::Group::new(g.delimiter(), static_lifetimes(g.stream()));
                group.set_span(g.span());
                out.push(proc_macro2::TokenTree::Group(group));
            }
            other => out.push(other),
        }
    }
    out.into_iter().collect()
}

/// Keep conditional-compilation gates without copying function-only attributes onto let bindings.
fn cfg_gate(meta: &syn::Meta) -> syn::Result<Option<syn::Meta>> {
    if meta.path().is_ident("cfg") {
        return Ok(Some(meta.clone()));
    }
    if !meta.path().is_ident("cfg_attr") {
        return Ok(None);
    }
    let syn::Meta::List(list) = meta else {
        return Err(syn::Error::new_spanned(
            meta,
            "expected cfg_attr(predicate, attribute)",
        ));
    };
    let args = list.parse_args_with(
        syn::punctuated::Punctuated::<syn::Meta, syn::Token![,]>::parse_terminated,
    )?;
    if args.len() < 2 {
        return Err(syn::Error::new_spanned(
            meta,
            "expected cfg_attr(predicate, attribute)",
        ));
    }
    let mut args = args.iter();
    let predicate = args.next().unwrap();
    let mut gates = Vec::new();
    for attr in args {
        if let Some(gate) = cfg_gate(attr)? {
            gates.push(gate);
        }
    }
    Ok(if gates.is_empty() {
        None
    } else {
        Some(syn::parse_quote!(cfg_attr(#predicate, #(#gates),*)))
    })
}

fn validate_register_processor_attr(attr: &syn::Attribute) -> syn::Result<()> {
    if !matches!(&attr.meta, syn::Meta::Path(_))
        && !matches!(&attr.meta, syn::Meta::List(list) if list.tokens.is_empty())
    {
        return Err(syn::Error::new_spanned(
            attr,
            "#[register_processor] takes no arguments; set `poll_interval` or `deadline` on #[processor]",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::process::Command;

    use quote::quote;

    use super::{ProcessorRun, expand_custom_processor};

    #[test]
    fn conditional_registration_gates_initialization_and_execution() {
        let module: syn::ItemMod = syn::parse_quote! {
            mod keyboard {
                #[cfg(all())]
                #[register_processor]
                fn enabled() -> Worker {
                    initialized.set(initialized.get() + 1);
                    Worker(&started)
                }

                #[cfg(any())]
                #[register_processor]
                fn disabled() -> Missing { must_not_compile() }

                #[cfg_attr(all(), cfg_attr(all(), cfg(any())), inline)]
                #[register_processor]
                fn nested_disabled() -> Missing { must_not_compile() }
            }
        };
        let mut initializers = Vec::new();
        let mut executors = Vec::new();
        for item in &module.content.unwrap().1 {
            let syn::Item::Fn(item) = item else {
                unreachable!()
            };
            let registration = item
                .attrs
                .iter()
                .find(|a| a.path().is_ident("register_processor"))
                .unwrap();
            let (init, ProcessorRun::Join(exec)) =
                expand_custom_processor(item, registration, false).unwrap()
            else {
                panic!("expected join future when spawn = false");
            };
            initializers.push(init);
            executors.push(exec);
        }
        let source = quote! {
            extern crate self as rmk;
            use std::cell::Cell;
            mod core_traits {
                pub(crate) trait Runnable {
                    async fn run(&mut self) -> !;
                }
            }
            struct Worker<'a>(&'a Cell<u8>);
            impl core_traits::Runnable for Worker<'_> {
                async fn run(&mut self) -> ! {
                    self.0.set(self.0.get() + 1);
                    core::future::pending().await
                }
            }
            fn main() {
                let initialized = Cell::new(0);
                let started = Cell::new(0);
                #(#initializers)*
                assert_eq!(initialized.get(), 1);
                assert_eq!(started.get(), 0);
                let mut context = std::task::Context::from_waker(std::task::Waker::noop());
                #({
                    let mut task = ::std::pin::pin!(#executors);
                    assert!(::std::future::Future::poll(task.as_mut(), &mut context).is_pending());
                })*
                assert_eq!(started.get(), 1);
            }
        };
        let dir = std::env::temp_dir().join(format!(
            "rmk-processor-cfg-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos(),
        ));
        std::fs::create_dir(&dir).unwrap();
        let input = dir.join("main.rs");
        let binary = dir.join(format!("probe{}", std::env::consts::EXE_SUFFIX));
        std::fs::write(&input, source.to_string()).unwrap();
        let compiled = Command::new(std::env::var_os("RUSTC").unwrap_or_else(|| "rustc".into()))
            .args(["--edition=2024", "--crate-name=cfg_registration"])
            .arg(&input)
            .arg("-o")
            .arg(&binary)
            .output()
            .unwrap();
        assert!(
            compiled.status.success(),
            "{}",
            String::from_utf8_lossy(&compiled.stderr)
        );
        let executed = Command::new(&binary).output().unwrap();
        assert!(
            executed.status.success(),
            "{}",
            String::from_utf8_lossy(&executed.stderr)
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn spawn_custom_processor_separates_init_from_spawn_and_rewrites_lifetimes() {
        let item: syn::ItemFn = syn::parse_quote! {
            #[cfg(feature = "sensor")]
            #[register_processor]
            fn sensor() -> Sensor<'_> {
                Sensor::new(p.P0_10)
            }
        };
        let registration = item
            .attrs
            .iter()
            .find(|a| a.path().is_ident("register_processor"))
            .unwrap();

        let (init, ProcessorRun::Spawn(spawned)) =
            expand_custom_processor(&item, registration, true).unwrap()
        else {
            panic!("expected spawn tokens");
        };
        let init_str = init.to_string();
        let spawn_str = spawned.to_string();
        // Init constructs the value without spawning yet (so entry runs after init `.await`s).
        assert!(init_str.contains("let mut sensor ="), "{init_str}");
        assert!(!init_str.contains("spawn_runners !"), "{init_str}");
        // Spawn is cfg-gated and rewrites `'_` to `'static`.
        assert!(
            spawn_str.contains("# [cfg (feature = \"sensor\")]"),
            "{spawn_str}"
        );
        assert!(
            spawn_str.contains("spawn_runners ! (spawner , sensor : Sensor < 'static > = sensor)"),
            "{spawn_str}"
        );
    }

    #[test]
    fn spawn_custom_processor_joins_when_return_type_omitted() {
        let item: syn::ItemFn = syn::parse_quote! {
            #[register_processor]
            fn omitted() {
                Sensor::new()
            }
        };
        let registration = item
            .attrs
            .iter()
            .find(|a| a.path().is_ident("register_processor"))
            .unwrap();
        let (_, run) = expand_custom_processor(&item, registration, true).unwrap();
        assert!(matches!(run, ProcessorRun::Join(_)));
    }

    #[test]
    fn spawn_custom_processor_rejects_unnameable_return_types_under_cfg() {
        for fn_src in [
            "#[cfg(feature = \"extra\")] #[register_processor] fn proc_a() -> impl rmk::core_traits::Runnable { todo!() }",
            "#[cfg(feature = \"extra\")] #[register_processor] fn proc_b() -> MyProc<_> { todo!() }",
            "#[cfg(feature = \"extra\")] #[register_processor] fn proc_c() -> &MyProc { todo!() }",
        ] {
            let item: syn::ItemFn = syn::parse_str(fn_src).unwrap();
            let registration = item
                .attrs
                .iter()
                .find(|a| a.path().is_ident("register_processor"))
                .unwrap();

            assert!(matches!(
                expand_custom_processor(&item, registration, false)
                    .unwrap()
                    .1,
                ProcessorRun::Join(_)
            ));
            let (init, run) = expand_custom_processor(&item, registration, true).unwrap();
            let init_str = init.to_string();
            assert!(
                init_str.contains("# [cfg (feature = \"extra\")]"),
                "{init_str}"
            );
            assert!(init_str.contains("compile_error !"), "{init_str}");
            assert!(
                init_str.contains("requires a concrete `'static` return type"),
                "{init_str}"
            );
            assert!(matches!(run, ProcessorRun::Spawn(ts) if ts.is_empty()));
        }
    }
}
