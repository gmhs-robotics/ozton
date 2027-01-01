use std::collections::BTreeSet;

use ozton_robot::{
    Device, DeviceKind, MotorKind, Robot,
    assembly::{DifferentialHardware, DriveMotor, TrackingSensor},
    calibration::Calibration,
    wiring::{AccessoryKind, AdiDevice, Hardware, Owner},
};
use proc_macro2::{Ident, TokenStream};
use quote::{format_ident, quote};

#[derive(Default)]
pub(super) struct DeviceGenerated {
    pub struct_fields: Vec<TokenStream>,
    pub field_inits: Vec<TokenStream>,
    pub owned: Vec<TokenStream>,
}

impl DeviceGenerated {
    fn insert(&mut self, name: &Ident, ty: TokenStream, init: TokenStream) {
        self.struct_fields.push(quote!(pub #name: #ty));
        self.field_inits.push(quote!(#name: #init));
    }
}

#[derive(Default)]
pub(super) struct DifferentialGenerated {
    pub aliases: TokenStream,
    pub fields: TokenStream,
    pub build: TokenStream,
    pub init: TokenStream,
}

pub(super) fn build_device_tokens(robot: &Robot, hardware: &Hardware<'_>) -> DeviceGenerated {
    let mut root = DeviceGenerated::default();
    for claim in hardware.ports.values() {
        if matches!(claim.owner, Owner::Radio | Owner::Unassigned) {
            continue;
        }
        let dev = claim.device;
        let port_ident = format_ident!("port_{}", dev.port);
        let (base_ty, base_init) = device_type_and_init(dev, &port_ident);

        let (ty, init) = if let Some(mount) = dev.mount
            && dev.kind != DeviceKind::Motor
        {
            let [rx, fy, uz] = mount.rebased_xyz(robot.geometry.tracking_origin);
            let yaw_rad = mount.yaw.radians();
            (
                quote!(::ozton::tracking::Mounted<#base_ty>),
                quote!(
                    ::ozton::tracking::Mounted::new(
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
                ),
            )
        } else {
            (base_ty, base_init)
        };
        if claim.owner == Owner::Field {
            root.insert(&format_ident!("{}", claim.name), ty, init);
        } else {
            root.owned.push(quote!(let #port_ident=#init;));
        }
    }
    generate_accessories(hardware, &mut root);
    root
}

fn device_type_and_init(dev: &Device, port_ident: &Ident) -> (TokenStream, TokenStream) {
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

pub(super) fn build_port_entries(hardware: &Hardware<'_>) -> Vec<TokenStream> {
    hardware
        .ports
        .values()
        .map(|claim| {
            let dev = claim.device;
            let name = claim.name;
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
        .chain(accessory_port_entries(hardware))
        .collect()
}

fn generate_accessories(hardware: &Hardware<'_>, root: &mut DeviceGenerated) {
    use AccessoryKind::*;
    let mut expanders = BTreeSet::new();
    for accessory in &hardware.accessories {
        let name = format_ident!("{}", accessory.name);
        let smart = accessory.kind.smart_port().map(|number| {
            let field = format_ident!("port_{number}");
            quote!(__p.#field)
        });
        let (ty, init) = match &accessory.kind {
            Display {} => (
                quote!(::ozton::vexide::display::Display),
                quote!(__p.display),
            ),
            PrimaryController {} => (
                quote!(::ozton::vexide::controller::Controller),
                quote!(__p.primary_controller),
            ),
            PartnerController {} => (
                quote!(::ozton::vexide::controller::Controller),
                quote!(__p.partner_controller),
            ),
            Optical { .. } => new_with(
                quote!(::ozton::vexide::smart::optical::OpticalSensor),
                quote!(#smart),
            ),
            Vision { .. } => new_with(
                quote!(::ozton::vexide::smart::vision::VisionSensor),
                quote!(#smart),
            ),
            AiVision { .. } => new_with(
                quote!(::ozton::vexide::smart::ai_vision::AiVisionSensor),
                quote!(#smart),
            ),
            Electromagnet { .. } => new_with(
                quote!(::ozton::vexide::smart::electromagnet::Electromagnet),
                quote!(#smart),
            ),
            Gps {
                offset_m: [x, y],
                position_m: [px, py],
                heading_deg,
                ..
            } => new_with(
                quote!(::ozton::vexide::smart::gps::GpsSensor),
                quote!(#smart,
                    ::ozton::vexide::math::Point2{x:#x, y:#y},
                    ::ozton::vexide::math::Point2{x:#px, y:#py}, #heading_deg),
            ),
            Serial { baud, .. } => {
                let ty = quote!(::ozton::vexide::smart::serial::SerialPort);
                (ty.clone(), quote!(#ty::open(#smart,#baud).await))
            }
            RadioLink {
                link_id, manager, ..
            } => {
                let ty = quote!(::ozton::vexide::smart::link::RadioLink);
                let role = if *manager {
                    quote!(Manager)
                } else {
                    quote!(Worker)
                };
                (
                    ty.clone(),
                    quote!(#ty::open(#smart,#link_id,::ozton::vexide::smart::link::LinkType::#role)),
                )
            }
            Adi {
                port,
                expander,
                device,
            } => {
                let bank = if let Some(number) = expander {
                    let bank = format_ident!("__expander_{number}");
                    if expanders.insert(number) {
                        root.owned.push(quote!(let #bank = ::ozton::vexide::smart::expander::AdiExpander::new(#smart);));
                    }
                    bank
                } else {
                    format_ident!("__p")
                };
                let letter = char::from(b'a' + port - 1);
                let field = format_ident!("adi_{letter}");
                let second = if device.paired() {
                    let next = format_ident!("adi_{}", char::from(b'a' + port));
                    Some(quote!(#bank.#next))
                } else {
                    None
                };
                adi(*device, quote!(#bank.#field), second)
            }
        };
        root.insert(&name, ty, init);
    }
}

fn new_with(ty: TokenStream, args: TokenStream) -> (TokenStream, TokenStream) {
    let init = quote!(<#ty>::new(#args));
    (ty, init)
}

fn adi(
    device: AdiDevice,
    port: TokenStream,
    second: Option<TokenStream>,
) -> (TokenStream, TokenStream) {
    use AdiDevice::*;
    let path = quote!(::ozton::vexide::adi);
    match device {
        AnalogIn => new_with(quote!(#path::analog::AdiAnalogIn), port),
        DigitalIn => new_with(quote!(#path::digital::AdiDigitalIn), port),
        DigitalOut { high } => {
            let level = if high { quote!(High) } else { quote!(Low) };
            new_with(
                quote!(#path::digital::AdiDigitalOut),
                quote!(#port,#path::digital::LogicLevel::#level),
            )
        }
        Accelerometer { high } => {
            let sensitivity = if high { quote!(High) } else { quote!(Low) };
            new_with(
                quote!(#path::accelerometer::AdiAccelerometer),
                quote!(#port,#path::accelerometer::Sensitivity::#sensitivity),
            )
        }
        AddressableLed { length } => {
            let length = usize::from(length);
            new_with(quote!(#path::addrled::AdiAddrLed<#length>), port)
        }
        Encoder { ticks } => new_with(
            quote!(#path::encoder::AdiEncoder<#ticks>),
            quote!(#port,#second),
        ),
        Gyroscope => new_with(quote!(#path::gyroscope::AdiGyroscope), port),
        LightSensor => new_with(quote!(#path::light_sensor::AdiLightSensor), port),
        LineTracker => new_with(quote!(#path::line_tracker::AdiLineTracker), port),
        Motor { slew } => new_with(quote!(#path::motor::AdiMotor), quote!(#port,#slew)),
        Potentiometer { legacy } => {
            let model = if legacy { quote!(Legacy) } else { quote!(V2) };
            new_with(
                quote!(#path::potentiometer::AdiPotentiometer),
                quote!(#port,#path::potentiometer::PotentiometerType::#model),
            )
        }
        PwmOut => new_with(quote!(#path::pwm::AdiPwmOut), port),
        RangeFinder => new_with(
            quote!(#path::range_finder::AdiRangeFinder),
            quote!(#port,#second),
        ),
        Servo => new_with(quote!(#path::servo::AdiServo), port),
    }
}

fn accessory_port_entries(hardware: &Hardware<'_>) -> Vec<TokenStream> {
    use AccessoryKind::*;
    let mut seen = BTreeSet::new();
    let mut entries = Vec::new();
    for accessory in &hardware.accessories {
        let Some(port) = accessory.kind.smart_port() else {
            continue;
        };
        if !seen.insert(port) {
            continue;
        }
        let (device, label) = match accessory.kind {
            Display {} | PrimaryController {} | PartnerController {} => continue,
            Adi { .. } => (quote!(AdiExpander), "ADI expander"),
            Optical { .. } => (quote!(Optical), accessory.name.as_str()),
            Vision { .. } => (quote!(Vision), accessory.name.as_str()),
            AiVision { .. } => (quote!(AiVision), accessory.name.as_str()),
            Electromagnet { .. } => (quote!(Electromagnet), accessory.name.as_str()),
            Gps { .. } => (quote!(Gps), accessory.name.as_str()),
            Serial { .. } => (quote!(Serial), accessory.name.as_str()),
            RadioLink { .. } => (quote!(Radio), accessory.name.as_str()),
        };
        entries.push(quote!(::ozton::ui::menu::ExpectedPort::new(#port,::ozton::ui::menu::PortDevice::#device,#label)));
    }
    entries
}

pub(super) fn calibration(profile: &Calibration) -> TokenStream {
    let motors = profile.motors.iter().filter_map(|(port, m)| {
        let model = m.feedforward?;
        let load = model.load_v;
        let ks = model.ks_v;
        let kv = model.kv_v_s_rad;
        let ka = model.ka_v_s2_rad;
        Some(quote! { (#port,::ozton::calibration::MotorModel {
            load_v:#load, ks_v:#ks, kv_v_s_rad:#kv, ka_v_s2_rad:#ka
        }) })
    });
    let ranges = profile.ranges.iter().map(|(port, range)| {
        let sigma = range.sigma_m;
        quote! { (#port,#sigma) }
    });
    let gyros = profile
        .gyro_sigma_rad_s
        .iter()
        .map(|(port, sigma)| quote! { (#port,#sigma) });
    quote! {
        ::ozton::calibration::Calibration {
            motor_models: &[#(#motors),*],
            range_sigma_m: &[#(#ranges),*],
            gyro_sigma_rad_s: &[#(#gyros),*],
        }
    }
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

// Consume each drive port once and expose an ordinary tracking-source tuple.
pub(super) fn differential(hw: &Ident, drive: &DifferentialHardware) -> DifferentialGenerated {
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
                sources.push(quote!(
                    ::ozton::tracking::odometric::wheel::MountedWheel::mounted(
                        #field, ::ozton::qty!((#diameter_m) m), None
                    )
                ));
            }
        }
    }
    let fields = quote! {
        pub model: ::ozton::drivetrain::Differential<::ozton::drivetrain::Footprint>,
        pub tracking: #tracking,
        pub velocity: ::ozton::localization::VelocityConfig,
    };
    let init = quote! { model,tracking,velocity:#velocity, };
    let ty = format_ident!("{hw}Drive");
    let name = format_ident!("{}", drive.name);
    DifferentialGenerated {
        aliases: quote! {
            pub struct #ty { #fields }
            pub type #tracking=(#(#types,)* ::ozton::tracking::odometric::DifferentialTracking,);
            pub type #drivetrain<B=()> = ::ozton::drivetrain::Drivetrain<
                ::ozton::drivetrain::Differential<::ozton::drivetrain::Footprint>,
                ::ozton::tracking::Tracking<#tracking>,::ozton::localization::Localization<B>>;
        },
        fields: quote!(pub #name: #ty,),
        build: quote! {
            let model=::ozton::drivetrain::Differential::new(#left,#right)
                .with_motor_balance(#balance)
                .with_footprint(#hw::footprint()?)
                .with_wheel_calibration(::ozton::qty!((#width) m),::ozton::qty!((#diameter) m),[#lg,#rg])?;
            let tracking=(#(#sources,)* model.encoder_source()?,);
        },
        init: quote!(#name: #ty { #init },),
    }
}
