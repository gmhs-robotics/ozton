use proc_macro2::TokenStream as Tokens;

use super::*;

pub(super) fn build_device_tokens(
    robot: &Robot,
    claimed: &std::collections::BTreeSet<u8>,
) -> (Vec<Tokens>, Vec<Tokens>, Vec<Tokens>) {
    let mut owned = Vec::new();
    let mut fields = Vec::new();
    let mut inits = Vec::new();

    for (name, dev) in &robot.devices {
        if dev.kind == DeviceKind::Radio {
            continue;
        }
        let field_ident = Ident::new(name, Span::call_site());
        let port_ident = format_ident!("port_{}", dev.port);
        let (base_ty, base_init) = device_type_and_init(dev, &port_ident);

        let (ty, init) = if let Some(mount) = dev.mount
            && !(claimed.contains(&dev.port) && dev.kind == DeviceKind::Motor)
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
        if claimed.contains(&dev.port) {
            owned.push(quote!(let #field_ident=#init;));
        } else {
            fields.push(quote!(pub #field_ident: #ty));
            inits.push(quote!(#field_ident: #init));
        }
    }
    (fields, inits, owned)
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

pub(super) fn build_port_entries(robot: &Robot) -> Vec<proc_macro2::TokenStream> {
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
