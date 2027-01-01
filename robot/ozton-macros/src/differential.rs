//! Consume each drive port once and expose an ordinary tracking-source tuple.

use ozton_robot::assembly::{DifferentialHardware, DriveMotor, TrackingSensor};
use proc_macro2::{Ident, TokenStream};
use quote::{format_ident, quote};
#[derive(Default)]
pub(super) struct Generated {
    pub aliases: TokenStream,
    pub fields: TokenStream,
    pub build: TokenStream,
    pub init: TokenStream,
}

fn port(number: u8) -> Ident {
    format_ident!("port_{number}")
}

fn side(motors: &[DriveMotor]) -> (TokenStream, TokenStream) {
    let ports = motors.iter().map(|m| port(m.port));
    let ratios = motors.iter().map(|m| m.wheel_turns_per_motor_turn);
    (
        quote!([#(#ports),*]),
        quote!(&[#(::ozton::drivetrain::WheelGearing::from_ratio(#ratios)),*]),
    )
}

pub(super) fn generate(hw: &Ident, drive: &DifferentialHardware) -> Generated {
    let tracking = format_ident!("{hw}Tracking");
    let drivetrain = format_ident!("{hw}Drivetrain");
    let (left, lg) = side(&drive.left);
    let (right, rg) = side(&drive.right);
    let width = drive.track_width_m;
    let diameter = drive.wheel_diameter_m;
    let balance = drive.motor_balance;
    let mut types = Vec::new();
    let mut sources = Vec::new();
    let mut velocity = quote!(::ozton::localization::VelocityConfig::new());
    let mut wheel_index = 0u8;
    for sensor in &drive.sensors {
        let number = sensor.port();
        let field = port(number);
        match sensor {
            TrackingSensor::Imu(_) => {
                types.push(quote!(::ozton::tracking::inertial::InertialSensorTracking));
                sources.push(quote!(::ozton::tracking::inertial::InertialSensorTracking::mounted(#field).with_planar_acceleration(true)));
                velocity = quote!(#hw::calibration().velocity(#number,#velocity));
            }
            TrackingSensor::Range(_) => {
                types.push(quote!(::ozton::tracking::range::DistanceTracker));
                sources.push(quote!(#hw::calibration().range(::ozton::tracking::range::DistanceTracker::mounted(#field))));
            }
            TrackingSensor::Wheel { diameter_m, .. } => {
                types.push(quote!(
                    ::ozton::tracking::odometric::wheel::MountedWheel<
                        ::ozton::tracking::odometric::wheel::TrackingWheel<
                            ::ozton::vexide::smart::rotation::RotationSensor,
                        >,
                    >
                ));
                sources.push(quote!(#hw::calibration().wheel(#wheel_index,
                    ::ozton::tracking::odometric::wheel::MountedWheel::mounted(#field,::ozton::qty!((#diameter_m) m),None))));
                wheel_index += 1;
            }
        }
    }
    let fields = quote! {
        pub model: ::ozton::drivetrain::Differential<::ozton::drivetrain::Footprint>,
        pub tracking: #tracking,
        pub velocity: ::ozton::localization::VelocityConfig,
    };
    let init = quote! { model,tracking,velocity:#velocity, };
    let (groups, fields, init) = if drive.robot.wiring.is_some() {
        let ty = format_ident!("{hw}Drive");
        (
            quote!(pub struct #ty { #fields }),
            quote!(pub drivetrain: #ty,),
            quote!(drivetrain: #ty { #init },),
        )
    } else {
        (TokenStream::new(), fields, init)
    };
    Generated {
        aliases: quote! {
            #groups
            pub type #tracking=(#(#types,)* ::ozton::tracking::odometric::DifferentialTracking,);
            pub type #drivetrain<B=()> = ::ozton::drivetrain::Drivetrain<
                ::ozton::drivetrain::Differential<::ozton::drivetrain::Footprint>,
                ::ozton::tracking::Tracking<#tracking>,::ozton::localization::Localization<B>>;
        },
        fields,
        build: quote! {
            let model=::ozton::drivetrain::Differential::new(#left,#right)
                .with_motor_balance(#balance)
                .with_footprint(footprint)
                .with_wheel_calibration(::ozton::qty!((#width) m),::ozton::qty!((#diameter) m),[#lg,#rg])?;
            let tracking=(#(#sources,)* model.encoder_source()?,);
        },
        init,
    }
}
