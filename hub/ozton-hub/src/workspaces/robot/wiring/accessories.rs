use ozton_robot::{
    assembly::CadHardware,
    wiring::{Accessory, AccessoryKind, AdiDevice},
};

use super::controls;
use crate::Form;

pub(super) fn title(kind: &AccessoryKind) -> &'static str {
    use AccessoryKind::*;
    match kind {
        Display {} => "Brain display",
        PrimaryController {} => "Primary controller",
        PartnerController {} => "Partner controller",
        Optical { .. } => "Optical sensor",
        Vision { .. } => "Vision sensor",
        AiVision { .. } => "AI Vision sensor",
        Electromagnet { .. } => "Electromagnet",
        Gps { .. } => "GPS sensor",
        Serial { .. } => "Serial port",
        RadioLink { .. } => "Radio link",
        Adi { device, .. } => match device {
            AdiDevice::DigitalIn => "Digital input / switch",
            AdiDevice::DigitalOut { .. } => "Digital output / solenoid",
            AdiDevice::AnalogIn => "Analog input",
            AdiDevice::Accelerometer { .. } => "Accelerometer",
            AdiDevice::AddressableLed { .. } => "Addressable LEDs",
            AdiDevice::Encoder { .. } => "Quadrature encoder",
            AdiDevice::Gyroscope => "Gyroscope",
            AdiDevice::LightSensor => "Light sensor",
            AdiDevice::LineTracker => "Line tracker",
            AdiDevice::Motor { .. } => "Three-wire motor",
            AdiDevice::Potentiometer { .. } => "Potentiometer",
            AdiDevice::PwmOut => "PWM output",
            AdiDevice::RangeFinder => "Range finder",
            AdiDevice::Servo => "Servo",
        },
    }
}

pub(super) fn tile_label(kind: &AccessoryKind) -> &'static str {
    match kind {
        AccessoryKind::Display {} => "Display",
        AccessoryKind::PrimaryController {} => "Controller",
        AccessoryKind::PartnerController {} => "Partner",
        AccessoryKind::Electromagnet { .. } => "Magnet",
        AccessoryKind::Adi { device, .. } => match device {
            AdiDevice::DigitalIn => "Digital in",
            AdiDevice::DigitalOut { .. } => "Digital out",
            AdiDevice::Encoder { .. } => "Encoder",
            AdiDevice::AddressableLed { .. } => "LED strip",
            AdiDevice::Motor { .. } => "Motor",
            AdiDevice::Potentiometer { .. } => "Pot",
            AdiDevice::Accelerometer { .. } => "Accel",
            _ => title(kind).trim_end_matches(" sensor"),
        },
        _ => title(kind).trim_end_matches(" sensor"),
    }
}

pub(super) fn catalog() -> Vec<AccessoryKind> {
    use AccessoryKind::*;
    vec![
        Display {},
        PrimaryController {},
        PartnerController {},
        Optical { port: 0 },
        Vision { port: 0 },
        AiVision { port: 0 },
        Electromagnet { port: 0 },
        Gps {
            port: 0,
            offset_m: [0.; 2],
            position_m: [0.; 2],
            heading_deg: 0.,
        },
        Serial {
            port: 0,
            baud: 115200,
        },
        RadioLink {
            port: 0,
            link_id: String::new(),
            manager: false,
        },
    ]
}
pub(super) fn three_wire() -> Vec<AccessoryKind> {
    use AdiDevice::*;
    [
        DigitalIn,
        DigitalOut { high: false },
        AnalogIn,
        Accelerometer { high: false },
        AddressableLed { length: 1 },
        Encoder { ticks: 360 },
        Gyroscope,
        LightSensor,
        LineTracker,
        Motor { slew: false },
        Potentiometer { legacy: false },
        PwmOut,
        RangeFinder,
        Servo,
    ]
    .into_iter()
    .map(|device| AccessoryKind::Adi {
        port: 0,
        expander: None,
        device,
    })
    .collect()
}

pub(super) fn icon(kind: &AccessoryKind) -> &'static str {
    use AccessoryKind::*;
    match kind {
        Display {} => "brain",
        PrimaryController {} | PartnerController {} => "controller",
        Optical { .. } => "eye",
        Vision { .. } | AiVision { .. } => "camera",
        Electromagnet { .. } => "zap",
        Gps { .. } => "crosshair",
        Serial { .. } => "terminal",
        RadioLink { .. } => "radio",
        Adi { device, .. } => match device {
            AdiDevice::Encoder { .. } | AdiDevice::Potentiometer { .. } => "rotate_cw",
            AdiDevice::Motor { .. } | AdiDevice::Servo => "motor",
            AdiDevice::Gyroscope | AdiDevice::Accelerometer { .. } => "sim",
            AdiDevice::LightSensor | AdiDevice::AddressableLed { .. } => "sun",
            AdiDevice::RangeFinder => "ruler",
            AdiDevice::LineTracker => "eye",
            _ => "plug",
        },
    }
}

pub(super) fn port_label(kind: &AccessoryKind) -> String {
    if let AccessoryKind::Adi {
        port,
        expander,
        device,
    } = kind
    {
        if !(1..=8).contains(port) {
            return "+".into();
        }
        let letter = char::from(b'A' + port - 1);
        let pair = if device.paired() {
            format!("+{}", char::from(b'A' + port))
        } else {
            String::new()
        };
        return format!(
            "{}{letter}{pair}",
            expander.map(|p| format!("{p}·")).unwrap_or_default()
        );
    }
    kind.smart_port()
        .map(|p| if p == 0 { "+".into() } else { p.to_string() })
        .unwrap_or_default()
}

pub(super) fn select_port(ui: &mut Form, hardware: &mut CadHardware, id: &str) -> bool {
    use AccessoryKind::*;
    let Some(wiring) = hardware.wiring.as_mut() else {
        return false;
    };
    let mut smart = std::collections::BTreeSet::new();
    let mut banks = std::collections::BTreeSet::new();
    let mut adi = std::collections::BTreeSet::new();
    smart.extend(hardware.components.values().filter_map(|p| p.smart_port));
    for (key, other) in &wiring.accessories {
        if key == id {
            continue;
        }
        if let Adi {
            port,
            expander,
            device,
        } = other.kind
        {
            if let Some(p) = expander {
                banks.insert(p);
            }
            adi.insert((expander, port));
            if device.paired() {
                adi.insert((expander, port.saturating_add(1)));
            }
        } else if let Some(port) = other.kind.smart_port() {
            smart.insert(port);
        }
    }
    let Some(accessory) = wiring.accessories.get_mut(id) else {
        return false;
    };
    match &mut accessory.kind {
        Display {} | PrimaryController {} | PartnerController {} => true,
        Adi {
            port,
            expander,
            device,
        } => {
            let prior = *expander;
            ui.select(
                "Three-wire bank",
                expander,
                std::iter::once((None, "Brain".into())).chain(
                    (1..=21)
                        .filter(|p| !smart.contains(p))
                        .map(|p| (Some(p), format!("Expander P{p}"))),
                ),
            );
            if prior != *expander {
                *port = 0;
            }
            let paired = device.paired();
            if paired {
                ui.weak("Select the first port of a free pair.")
            }
            if let Some(number) = controls::ports(ui, true, |n| {
                let free = |n| !adi.contains(&(*expander, n));
                (
                    free(n) && (!paired || (n % 2 == 1 && free(n + 1))),
                    *port == n || (paired && *port != 0 && port.saturating_add(1) == n),
                )
            }) {
                *port = number;
                return true;
            }
            false
        }
        Optical { port }
        | Vision { port }
        | AiVision { port }
        | Electromagnet { port }
        | Gps { port, .. }
        | Serial { port, .. }
        | RadioLink { port, .. } => {
            if let Some(number) = controls::ports(ui, false, |n| {
                (!smart.contains(&n) && !banks.contains(&n), n == *port)
            }) {
                *port = number;
                return true;
            }
            false
        }
    }
}

pub(super) fn options(ui: &mut Form, accessory: &mut Accessory) {
    use AccessoryKind::*;
    match &mut accessory.kind {
        Gps {
            offset_m,
            position_m,
            heading_deg,
            ..
        } => {
            for (label, pair) in [
                ("Sensor offset", offset_m),
                ("Starting position", position_m),
            ] {
                ui.scope(label, |ui| {
                    ui.label(label);
                    ui.number(&mut pair[0], None, "X (m)");
                    ui.number(&mut pair[1], None, "Y (m)");
                });
            }
            ui.label("Initial heading");
            ui.number(heading_deg, Some(0.0..=360.0), "°");
        }
        RadioLink {
            link_id, manager, ..
        } => {
            ui.text(link_id, "Link ID");
            ui.toggle(manager, "Manager");
        }
        Serial { baud, .. } => {
            ui.number(baud, Some(1..=i32::MAX as u32), "baud");
        }
        Adi { device, .. } => adi_options(ui, device),
        _ => {}
    }
}
fn adi_options(ui: &mut Form, device: &mut AdiDevice) {
    use AdiDevice::*;
    match device {
        DigitalOut { high } => {
            ui.toggle(high, "Start high");
        }
        Accelerometer { high } => {
            ui.toggle(high, "6 g range");
        }
        AddressableLed { length } => {
            ui.number(length, Some(1..=64), "LEDs");
        }
        Encoder { ticks } => {
            ui.label("Ticks per revolution");
            ui.number(ticks, Some(1..=u32::MAX), "");
        }
        Motor { slew } => {
            ui.toggle(slew, "Slew rate control");
        }
        Potentiometer { legacy } => {
            ui.toggle(legacy, "Legacy EDR");
        }
        _ => {}
    }
}
