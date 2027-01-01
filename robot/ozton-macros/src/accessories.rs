use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::wiring::{AccessoryKind, AdiDevice, Hardware};
use proc_macro2::TokenStream;
use quote::{format_ident, quote};

use super::devices::Generated;

pub(super) fn generate<'a>(
    hardware: &'a Hardware<'_>,
    root: &mut Generated,
    groups: &mut BTreeMap<&'a str, Generated>,
) {
    use AccessoryKind::*;
    let mut expanders = BTreeSet::new();
    for (path, accessory) in &hardware.accessories {
        let (parent, name) = super::devices::split_path(path);
        let smart = accessory.kind.smart_port().map(|number| {
            let field = format_ident!("port_{number}");
            quote!(__p.#field)
        });
        let (ty, init) = match &accessory.kind {
            Display => (
                quote!(::ozton::vexide::display::Display),
                quote!(__p.display),
            ),
            PrimaryController => (
                quote!(::ozton::vexide::controller::Controller),
                quote!(__p.primary_controller),
            ),
            PartnerController => (
                quote!(::ozton::vexide::controller::Controller),
                quote!(__p.partner_controller),
            ),
            Optical { .. } => new(
                quote!(::ozton::vexide::smart::optical::OpticalSensor),
                quote!(#smart),
            ),
            Vision { .. } => new(
                quote!(::ozton::vexide::smart::vision::VisionSensor),
                quote!(#smart),
            ),
            AiVision { .. } => new(
                quote!(::ozton::vexide::smart::ai_vision::AiVisionSensor),
                quote!(#smart),
            ),
            Electromagnet { .. } => new(
                quote!(::ozton::vexide::smart::electromagnet::Electromagnet),
                quote!(#smart),
            ),
            Gps {
                offset_m: [x, y],
                position_m: [px, py],
                heading_deg,
                ..
            } => new(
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
        groups.entry(parent).or_default().insert(&name, ty, init);
    }
}

fn new(ty: TokenStream, args: TokenStream) -> (TokenStream, TokenStream) {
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
        AnalogIn => new(quote!(#path::analog::AdiAnalogIn), port),
        DigitalIn => new(quote!(#path::digital::AdiDigitalIn), port),
        DigitalOut { high } => {
            let level = if high { quote!(High) } else { quote!(Low) };
            new(
                quote!(#path::digital::AdiDigitalOut),
                quote!(#port,#path::digital::LogicLevel::#level),
            )
        }
        Accelerometer { high } => {
            let sensitivity = if high { quote!(High) } else { quote!(Low) };
            new(
                quote!(#path::accelerometer::AdiAccelerometer),
                quote!(#port,#path::accelerometer::Sensitivity::#sensitivity),
            )
        }
        AddressableLed { length } => {
            let length = usize::from(length);
            new(quote!(#path::addrled::AdiAddrLed<#length>), port)
        }
        Encoder { ticks } => new(
            quote!(#path::encoder::AdiEncoder<#ticks>),
            quote!(#port,#second),
        ),
        Gyroscope => new(quote!(#path::gyroscope::AdiGyroscope), port),
        LightSensor => new(quote!(#path::light_sensor::AdiLightSensor), port),
        LineTracker => new(quote!(#path::line_tracker::AdiLineTracker), port),
        Motor { slew } => new(quote!(#path::motor::AdiMotor), quote!(#port,#slew)),
        Potentiometer { legacy } => {
            let model = if legacy { quote!(Legacy) } else { quote!(V2) };
            new(
                quote!(#path::potentiometer::AdiPotentiometer),
                quote!(#port,#path::potentiometer::PotentiometerType::#model),
            )
        }
        PwmOut => new(quote!(#path::pwm::AdiPwmOut), port),
        RangeFinder => new(
            quote!(#path::range_finder::AdiRangeFinder),
            quote!(#port,#second),
        ),
        Servo => new(quote!(#path::servo::AdiServo), port),
    }
}

pub(super) fn port_entries(hardware: &Hardware<'_>) -> Vec<TokenStream> {
    use AccessoryKind::*;
    let mut seen = BTreeSet::new();
    let mut entries = Vec::new();
    for (_, accessory) in &hardware.accessories {
        let Some(port) = accessory.kind.smart_port() else {
            continue;
        };
        if !seen.insert(port) {
            continue;
        }
        let (device, label) = match accessory.kind {
            Display | PrimaryController | PartnerController => continue,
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
