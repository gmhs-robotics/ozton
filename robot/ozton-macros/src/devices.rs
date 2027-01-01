use ozton_robot::wiring::{Hardware, Owner};
use proc_macro2::TokenStream as Tokens;

use super::*;

#[derive(Default)]
pub(super) struct Generated {
    pub struct_fields: Vec<Tokens>,
    pub field_inits: Vec<Tokens>,
    pub owned: Vec<Tokens>,
}

impl Generated {
    pub(super) fn insert(&mut self, name: &Ident, ty: Tokens, init: Tokens) {
        self.struct_fields.push(quote!(pub #name: #ty));
        self.field_inits.push(quote!(#name: #init));
    }
}
pub(super) fn build_device_tokens(robot: &Robot, hardware: &Hardware<'_>) -> Generated {
    let mut root = Generated::default();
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
    accessories::generate(hardware, &mut root);
    root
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

pub(super) fn build_port_entries(hardware: &Hardware<'_>) -> Vec<Tokens> {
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
        .chain(accessories::port_entries(hardware))
        .collect()
}
