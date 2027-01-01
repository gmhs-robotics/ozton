//! Application entrypoint attribute for Ozton robot firmware.
mod calibration;
mod devices;
mod differential;
mod entrypoint;

use std::path::PathBuf;

use devices::{build_device_tokens, build_port_entries};
use entrypoint::{entrypoint, extract_param_type_ident, validate_signature};
use ozton_robot::{Device, DeviceKind, Length, MotorKind, Robot};
use proc_macro::TokenStream;
use quote::{format_ident, quote};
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
            let generated = differential::generate(&hw_ident, drive);
            (&drive.robot, &drive.calibration, generated)
        }
        FirmwareHardware::Ports(robot, profile) => {
            (robot, profile, differential::Generated::default())
        }
    };
    let standalone = matches!(hardware, FirmwareHardware::Ports(..));
    let calibration = calibration::generate(profile);
    let differential::Generated {
        aliases,
        fields,
        build,
        init,
    } = generated;
    let attrs = std::mem::take(&mut function.attrs);
    function.sig.ident = Ident::new("__ozton_initialize", function.sig.ident.span());

    let devices::Generated {
        groups,
        struct_fields,
        field_inits,
        owned,
    } = build_device_tokens(&hw_ident, robot, &layout);
    let port_entries = build_port_entries(&layout);

    let g = &robot.geometry;
    let [width, length] = g.size();
    let [cx, cy] = g.center();
    let standalone_footprint =
        standalone.then(|| quote!(pub footprint: ::ozton::drivetrain::Footprint,));
    let standalone_init = standalone.then(|| quote!(footprint,));
    let [ox, oy, oz] = origin_metres(g.tracking_origin);

    let entrypoint = entrypoint(quote! {
        async move {
            let hw = match __ozton_build_hardware(__ozton_peripherals) {
                Ok(hw) => hw,
                Err(err) => return Err(err.into()),
            };
            __ozton_initialize(hw).await
        }
    });

    Ok(quote! {
        #[allow(dead_code)]
        const __OZTON_ROBOT_MODEL: &[u8] = include_bytes!(#abs_str);

        #groups
        #aliases
        impl #hw_ident {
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
            pub display: ::ozton::vexide::display::Display,
            pub controller: ::ozton::vexide::controller::Controller,
            pub partner_controller: ::ozton::vexide::controller::Controller,
            #standalone_footprint
            pub tracking_origin: ::ozton::math::units::Vec3<::ozton::math::uom::si::f64::Length>,
            pub ports: &'static [::ozton::ui::menu::ExpectedPort],
            #fields
            #(#struct_fields),*
        }

        #[allow(dead_code, clippy::approx_constant)]
        fn __ozton_build_hardware(
            __p: ::ozton::vexide::prelude::Peripherals,
        ) -> Result<#hw_ident, ::ozton::runtime::StartupError> {
            let tracking_origin = ::ozton::math::units::Vec3::new(
                ::ozton::math::qty!((#ox) m),
                ::ozton::math::qty!((#oy) m),
                ::ozton::math::qty!((#oz) m),
            );
            let footprint = ::ozton::drivetrain::Footprint::from_geometry_m([#width,#length],[#cx,#cy])
            .ok_or(::ozton::runtime::StartupError::InvalidChassis)?;

            #(#owned)*
            #build
            Ok(#hw_ident {
                #init
                display: __p.display,
                controller: __p.primary_controller,
                partner_controller: __p.partner_controller,
                #standalone_init
                tracking_origin,
                ports: __OZTON_PORTS,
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
