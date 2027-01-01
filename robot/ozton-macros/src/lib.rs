//! Application entrypoint attribute for Ozton robot firmware.
mod generate;

use std::path::PathBuf;

use ozton_robot::Length;
use proc_macro::TokenStream;
use quote::quote;
use syn::{FnArg, Ident, ItemFn, ReturnType, Type, parse_macro_input};

/// Generate owned hardware from the robot selected by the Hub project.
#[proc_macro_attribute]
pub fn main(args: TokenStream, input: TokenStream) -> TokenStream {
    let mut function = parse_macro_input!(input as ItemFn);
    if !args.is_empty() {
        return syn::Error::new_spanned(
            proc_macro2::TokenStream::from(args),
            "Use #[ozton::main] and configure the robot in Cargo.toml",
        )
        .to_compile_error()
        .into();
    }
    match expand_description(&mut function) {
        Ok(tokens) => tokens,
        Err(err) => err.to_compile_error().into(),
    }
}

fn expand_description(function: &mut ItemFn) -> syn::Result<TokenStream> {
    validate_signature(&function.sig)?;
    if std::env::var_os("OZTON_APP_BUILD_TARGET").is_none() {
        return Err(syn::Error::new_spanned(
            &function.sig.ident,
            "Build this project with Ozton Hub or ozton build",
        ));
    }
    let path_lit = &function.sig.ident;
    let manifest_dir = std::env::var("CARGO_MANIFEST_DIR")
        .map_err(|_| syn::Error::new_spanned(path_lit, "Missing Cargo project"))?;
    let root = PathBuf::from(&manifest_dir);
    let abs_path = ozton_robot::document::ProjectPaths::read(&root)
        .map_err(|error| {
            syn::Error::new_spanned(
                path_lit,
                format!("Open a CAD project in Ozton Hub: {error}"),
            )
        })?
        .robot_path(&root);
    let abs_str = abs_path
        .to_str()
        .ok_or_else(|| syn::Error::new_spanned(path_lit, "non-UTF-8 robot model path"))?;

    let hw_ident = extract_param_type_ident(&function.sig)?;
    let root = std::path::Path::new(&manifest_dir);
    let report = |err: ozton_robot::DescriptionError| {
        syn::Error::new_spanned(path_lit, format!("robot model error: {err}"))
    };
    use ozton_robot::assembly::FirmwareHardware;
    let hardware = FirmwareHardware::read(root, &abs_path).map_err(report)?;
    let layout = hardware.hardware().map_err(report)?;
    let (robot, profile, generated) = match &hardware {
        FirmwareHardware::Differential(drive) => {
            let generated = generate::differential(&hw_ident, drive);
            (&drive.robot, &drive.calibration, generated)
        }
        FirmwareHardware::Devices(robot, profile) => {
            (robot, profile, generate::DifferentialGenerated::default())
        }
    };
    let calibration = generate::calibration(profile);
    let generate::DifferentialGenerated {
        aliases,
        fields,
        build,
        init,
    } = generated;
    let attrs = std::mem::take(&mut function.attrs);
    function.sig.ident = Ident::new("__ozton_initialize", function.sig.ident.span());

    let generate::DeviceGenerated {
        struct_fields,
        field_inits,
        owned,
    } = generate::build_device_tokens(robot, &layout);
    let port_entries = generate::build_port_entries(&layout);

    let g = &robot.geometry;
    let [width, length] = g.size();
    let [cx, cy] = g.center();
    let [ox, oy, oz] = origin_metres(g.tracking_origin);

    let entrypoint = entrypoint(quote! {
        async move {
            let hw = match __ozton_build_hardware(__ozton_peripherals).await {
                Ok(hw) => hw,
                Err(err) => return Err(err.into()),
            };
            __ozton_initialize(hw).await
        }
    });

    Ok(quote! {
        #[allow(dead_code)]
        const __OZTON_ROBOT_MODEL: &[u8] = include_bytes!(#abs_str);

        #aliases
        #[allow(clippy::approx_constant)]
        impl #hw_ident {
            pub const fn ports() -> &'static [::ozton::ui::menu::ExpectedPort] { __OZTON_PORTS }

            pub fn tracking_origin() -> ::ozton::math::units::Vec3<::ozton::math::uom::si::f64::Length> {
                ::ozton::math::units::Vec3::new(
                    ::ozton::math::qty!((#ox) m),
                    ::ozton::math::qty!((#oy) m),
                    ::ozton::math::qty!((#oz) m),
                )
            }

            pub fn footprint() -> Result<::ozton::drivetrain::Footprint, ::ozton::runtime::StartupError> {
                ::ozton::drivetrain::Footprint::from_geometry_m([#width,#length],[#cx,#cy])
                    .ok_or(::ozton::runtime::StartupError::InvalidChassis)
            }

            /// Project calibration from Ozton Hub, resolved at compile time.
            pub const fn calibration() -> ::ozton::calibration::Calibration {
                #calibration
            }
        }

        #[allow(dead_code)]
        const __OZTON_PORTS: &[::ozton::ui::menu::ExpectedPort] = &[
            #(#port_entries),*
        ];

        #[allow(dead_code)]
        pub struct #hw_ident {
            #fields
            #(#struct_fields),*
        }

        #[allow(dead_code, clippy::approx_constant)]
        async fn __ozton_build_hardware(
            __p: ::ozton::vexide::prelude::Peripherals,
        ) -> Result<#hw_ident, ::ozton::runtime::StartupError> {
            #(#owned)*
            #build
            Ok(#hw_ident {
                #init
                #(#field_inits),*
            })
        }

        #(#attrs)*
        #function

        #entrypoint
    }
    .into())
}

fn origin_metres(origin: [Length; 3]) -> [f64; 3] {
    [origin[0].metres(), origin[1].metres(), origin[2].metres()]
}

// The upstream attribute emits absolute `::vexide` paths. Use its startup API
// through the Ozton facade so applications need only one direct dependency.
fn entrypoint(initialize: proc_macro2::TokenStream) -> proc_macro2::TokenStream {
    quote! {
        const _: () = {
            use ::ozton::vexide::program::{CodeSignature, ProgramOptions, ProgramOwner, ProgramType};

            #[cfg_attr(target_os = "vexos", unsafe(link_section = ".code_signature"))]
            #[used]
            #[unsafe(no_mangle)]
            static __VEXIDE_CODE_SIGNATURE: CodeSignature = CodeSignature::new(
                ProgramType::User,
                ProgramOwner::Partner,
                ProgramOptions::empty(),
            );
        };

        fn main() -> ::std::process::ExitCode {
            // SAFETY: This is the only call and the first operation in main.
            unsafe { ::ozton::vexide::startup::startup() };
            let Some(__ozton_peripherals) = ::ozton::vexide::peripherals::Peripherals::take() else {
                ::std::eprintln!("Robot peripherals are already in use");
                return ::std::process::ExitCode::FAILURE;
            };
            ::ozton::vexide::runtime::block_on(::ozton::runtime::run_with_metadata(
                ::ozton::build_metadata!(),
                #initialize,
            ))
        }
    }
}

fn validate_signature(sig: &syn::Signature) -> syn::Result<()> {
    if sig.ident != "main"
        || sig.asyncness.is_none()
        || sig.inputs.len() != 1
        || !sig.generics.params.is_empty()
        || sig.unsafety.is_some()
        || sig.constness.is_some()
        || sig.abi.is_some()
        || !matches!(sig.output, ReturnType::Type(..))
        || !matches!(sig.inputs.first(), Some(FnArg::Typed(_)))
    {
        return Err(syn::Error::new_spanned(
            sig,
            "expected `async fn main(arg: Hardware) -> InitResult<Runtime<Robot>>`",
        ));
    }
    Ok(())
}

fn extract_param_type_ident(sig: &syn::Signature) -> syn::Result<Ident> {
    let Some(FnArg::Typed(pat_type)) = sig.inputs.first() else {
        return Err(syn::Error::new_spanned(sig, "expected typed parameter"));
    };
    if let Type::Path(type_path) = pat_type.ty.as_ref()
        && type_path.qself.is_none()
        && let Some(ident) = type_path.path.get_ident()
    {
        return Ok(ident.clone());
    }
    Err(syn::Error::new_spanned(
        &pat_type.ty,
        "parameter type must be a plain identifier such as `Hardware`",
    ))
}
