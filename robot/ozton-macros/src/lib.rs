//! Application entrypoint attribute for Ozton robot firmware.
mod calibration;

use std::path::PathBuf;

use ozton_robot::{Device, DeviceKind, Length, MotorKind, Robot};
use proc_macro::TokenStream;
use proc_macro2::Span;
use quote::{format_ident, quote};
use syn::{FnArg, Ident, ItemFn, LitStr, ReturnType, Type, parse_macro_input};

/// Initialize an Ozton runtime, optionally generating a typed `Hardware` struct
/// from an `.ozcad` folder or a standalone `robot.yaml` description.
#[proc_macro_attribute]
pub fn main(args: TokenStream, input: TokenStream) -> TokenStream {
    let mut function = parse_macro_input!(input as ItemFn);
    let description_arg = if args.is_empty() {
        None
    } else {
        Some(parse_macro_input!(args as LitStr))
    };

    if let Err(err) = validate_signature(&function.sig) {
        return err.to_compile_error().into();
    }

    match description_arg {
        None => expand_raw(function),
        Some(path_lit) => match expand_description(&mut function, &path_lit) {
            Ok(tokens) => tokens,
            Err(err) => err.to_compile_error().into(),
        },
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
            "expected `async fn main(arg: Peripherals|Hardware) -> InitResult<Runtime<Robot>>`",
        ));
    }
    Ok(())
}

fn expand_raw(mut function: ItemFn) -> TokenStream {
    let attrs = std::mem::take(&mut function.attrs);
    function.sig.ident = Ident::new("__ozton_initialize", function.sig.ident.span());
    let entrypoint = entrypoint(quote! { __ozton_initialize(__ozton_peripherals) });
    quote! {
        #(#attrs)*
        #function

        #entrypoint
    }
    .into()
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

fn expand_description(function: &mut ItemFn, path_lit: &LitStr) -> syn::Result<TokenStream> {
    let manifest_dir = std::env::var("CARGO_MANIFEST_DIR").map_err(|_| {
        syn::Error::new_spanned(path_lit, "CARGO_MANIFEST_DIR is not set during expansion")
    })?;
    let mut abs_path = PathBuf::from(&manifest_dir).join(path_lit.value());
    let cad = abs_path.extension().is_some_and(|value| value == "ozcad");
    if cad {
        abs_path.push(ozton_robot::ozcad::OZCAD_MODEL_FILE);
    }
    let abs_str = abs_path
        .to_str()
        .ok_or_else(|| syn::Error::new_spanned(path_lit, "non-UTF-8 robot model path"))?;

    let robot = if cad {
        ozton_robot::ozcad::read_firmware_model(&abs_path)
    } else {
        Robot::read(&abs_path)
    }
    .map_err(|err| syn::Error::new_spanned(path_lit, format!("robot model error: {err}")))?;

    let calibration = calibration::generate(std::path::Path::new(&manifest_dir), &robot)
        .map_err(|err| syn::Error::new_spanned(path_lit, err))?;
    let hw_ident = extract_param_type_ident(&function.sig)?;
    let attrs = std::mem::take(&mut function.attrs);
    function.sig.ident = Ident::new("__ozton_initialize", function.sig.ident.span());

    let (struct_fields, field_inits) = build_device_tokens(&robot);
    let port_entries = build_port_entries(&robot);

    let g = &robot.geometry;
    let left_m = g.left.metres();
    let right_m = g.right.metres();
    let rear_m = g.rear.metres();
    let front_m = g.front.metres();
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
            pub footprint: ::ozton::math::path::clearance::Footprint,
            pub tracking_origin: ::ozton::math::units::Vec3<::ozton::math::uom::si::f64::Length>,
            pub ports: &'static [::ozton::ui::menu::ExpectedPort],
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
            let footprint = ::ozton::math::path::clearance::Footprint::from_extents(
                ::ozton::math::qty!((#left_m) m),
                ::ozton::math::qty!((#right_m) m),
                ::ozton::math::qty!((#rear_m) m),
                ::ozton::math::qty!((#front_m) m),
            )
            .and_then(|f| {
                f.with_reference_offset(::ozton::math::geometry::DVec2::new(#ox, #oy))
            })
            .ok_or(::ozton::runtime::StartupError::InvalidChassis)?;

            Ok(#hw_ident {
                display: __p.display,
                controller: __p.primary_controller,
                partner_controller: __p.partner_controller,
                footprint,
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

fn build_port_entries(robot: &Robot) -> Vec<proc_macro2::TokenStream> {
    let mut devices: Vec<(&String, &Device)> = robot.devices.iter().collect();
    devices.sort_by_key(|(_, dev)| dev.port);
    devices
        .into_iter()
        .map(|(name, dev)| {
            let port = dev.port;
            let label = dev.display_label(name);
            let kind = match dev.kind {
                DeviceKind::Radio => quote!(::ozton::ui::menu::PortDevice::Radio),
                DeviceKind::Motor => quote!(::ozton::ui::menu::PortDevice::Motor),
                DeviceKind::Rotation => quote!(::ozton::ui::menu::PortDevice::Rotation),
                DeviceKind::Inertial => quote!(::ozton::ui::menu::PortDevice::Inertial),
                DeviceKind::Distance => quote!(::ozton::ui::menu::PortDevice::Distance),
            };
            quote!(::ozton::ui::menu::ExpectedPort::new(#port, #kind, #label))
        })
        .collect()
}

fn build_device_tokens(
    robot: &Robot,
) -> (Vec<proc_macro2::TokenStream>, Vec<proc_macro2::TokenStream>) {
    let mut fields = Vec::new();
    let mut inits = Vec::new();

    for (name, dev) in &robot.devices {
        if dev.kind == DeviceKind::Radio {
            continue;
        }
        let field_ident = Ident::new(name, Span::call_site());
        let port_ident = format_ident!("port_{}", dev.port);
        let (base_ty, base_init) = device_type_and_init(dev, &port_ident);

        if let Some(mount) = dev.mount {
            let [rx, fy, uz] = mount.rebased_xyz(robot.geometry.tracking_origin);
            let yaw_rad = mount.yaw.radians();
            fields.push(quote!(pub #field_ident: ::ozton::tracking::Mounted<#base_ty>));
            inits.push(quote!(
                #field_ident: ::ozton::tracking::Mounted::new(
                    #base_init,
                    (
                        ::ozton::math::units::Vec3::new(
                            ::ozton::math::qty!((#rx) m),
                            ::ozton::math::qty!((#fy) m),
                            ::ozton::math::qty!((#uz) m),
                        ),
                        ::ozton::math::qty!((#yaw_rad) rad),
                    ),
                )
            ));
        } else {
            fields.push(quote!(pub #field_ident: #base_ty));
            inits.push(quote!(#field_ident: #base_init));
        }
    }

    (fields, inits)
}

fn device_type_and_init(
    dev: &Device,
    port_ident: &Ident,
) -> (proc_macro2::TokenStream, proc_macro2::TokenStream) {
    let dir = if dev.reversed {
        quote!(::ozton::vexide::math::Direction::Reverse)
    } else {
        quote!(::ozton::vexide::math::Direction::Forward)
    };
    match dev.kind {
        DeviceKind::Radio => (quote!(()), quote!(())),
        DeviceKind::Motor => {
            let ty = quote!(::ozton::vexide::smart::motor::Motor);
            let init = match dev.gearset.unwrap_or(MotorKind::Green) {
                MotorKind::Exp => {
                    quote!(::ozton::vexide::smart::motor::Motor::new_exp(__p.#port_ident, #dir))
                }
                MotorKind::Red => {
                    quote!(::ozton::vexide::smart::motor::Motor::new(__p.#port_ident, ::ozton::vexide::smart::motor::Gearset::Red, #dir))
                }
                MotorKind::Green => {
                    quote!(::ozton::vexide::smart::motor::Motor::new(__p.#port_ident, ::ozton::vexide::smart::motor::Gearset::Green, #dir))
                }
                MotorKind::Blue => {
                    quote!(::ozton::vexide::smart::motor::Motor::new(__p.#port_ident, ::ozton::vexide::smart::motor::Gearset::Blue, #dir))
                }
            };
            (ty, init)
        }
        DeviceKind::Rotation => (
            quote!(::ozton::vexide::smart::rotation::RotationSensor),
            quote!(::ozton::vexide::smart::rotation::RotationSensor::new(__p.#port_ident, #dir)),
        ),
        DeviceKind::Inertial => (
            quote!(::ozton::vexide::smart::imu::InertialSensor),
            quote!(::ozton::vexide::smart::imu::InertialSensor::new(__p.#port_ident)),
        ),
        DeviceKind::Distance => (
            quote!(::ozton::vexide::smart::distance::DistanceSensor),
            quote!(::ozton::vexide::smart::distance::DistanceSensor::new(__p.#port_ident)),
        ),
    }
}
