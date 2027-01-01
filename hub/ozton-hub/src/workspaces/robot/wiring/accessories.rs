use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::{
    wiring::{Accessory, AccessoryKind, AdiDevice, Wiring},
    Device,
};

use crate::Form;

pub(super) fn title(kind: &AccessoryKind) -> &'static str {
    use AccessoryKind::*;
    match kind {
        Display => "Brain display",
        PrimaryController => "Primary controller",
        PartnerController => "Partner controller",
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

pub(super) fn add(ui: &mut Form, wiring: &mut Wiring) -> bool {
    use AccessoryKind::*;
    let mut changed = false;
    let mut add = |ui: &mut Form, kind: AccessoryKind| {
        let taken = matches!(kind, Display | PrimaryController | PartnerController)
            && wiring.accessories.values().any(|entry| entry.kind == kind);
        if ui.enabled_action(!taken, title(&kind)) {
            let mut index = 1;
            while wiring.accessories.contains_key(&format!("device_{index}")) {
                index += 1;
            }
            let name = wiring.available_name(match kind {
                Display => "display",
                PrimaryController => "controller",
                _ => title(&kind),
            });
            wiring.accessories.insert(
                format!("device_{index}"),
                Accessory {
                    name,
                    group: None,
                    kind,
                },
            );
            changed = true;
        }
    };
    for kind in [
        Display,
        PrimaryController,
        PartnerController,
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
    ] {
        add(ui, kind);
    }
    ui.collapsing("Three-wire devices", |ui| {
        use AdiDevice::*;
        for device in [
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
        ] {
            add(
                ui,
                Adi {
                    port: 0,
                    expander: None,
                    device,
                },
            );
        }
    });
    changed
}

pub(super) fn edit(ui: &mut Form, wiring: &mut Wiring, devices: &BTreeMap<String, Device>) -> bool {
    let mut changed = false;
    let mut smart: BTreeSet<_> = devices.values().map(|device| device.port).collect();
    let mut banks = BTreeSet::new();
    let mut adi = BTreeSet::new();
    for accessory in wiring.accessories.values() {
        if let AccessoryKind::Adi {
            expander,
            port,
            device,
        } = accessory.kind
        {
            if let Some(number) = expander {
                banks.insert(number);
            }
            if port != 0 {
                adi.insert((expander, port));
                if device.paired() {
                    adi.insert((expander, port.saturating_add(1)));
                }
            }
        } else if let Some(port) = accessory.kind.smart_port() {
            smart.insert(port);
        }
    }
    let parents = super::parents(wiring);
    wiring.accessories.retain(|id, accessory| {
        let mut remove = false;
        ui.scope(id, |ui| {
            ui.strong(title(&accessory.kind));
            changed |= ui.text(&mut accessory.name, "Rust identifier");
            let previous_group = accessory.group.clone();
            ui.select("Parent", &mut accessory.group, parents.iter().cloned());
            changed |= previous_group != accessory.group;
            let previous = accessory.kind.clone();
            use AccessoryKind::*;
            match &mut accessory.kind {
                Display | PrimaryController | PartnerController => {}
                Adi {
                    expander,
                    port,
                    device,
                } => {
                    let options = std::iter::once((None, "Brain".into())).chain(
                        (1..=21)
                            .filter(|p| !smart.contains(p))
                            .map(|p| (Some(p), format!("Expander P{p}"))),
                    );
                    ui.select("Three-wire bank", expander, options);
                    if previous.smart_port() != *expander {
                        *port = 0;
                    }
                    let paired = device.paired();
                    let previous_port = *port;
                    let free = |number| {
                        !adi.contains(&(*expander, number))
                            || (previous_port != 0
                                && (number == previous_port
                                    || (paired && number == previous_port + 1)))
                    };
                    let options = (1..=8u8)
                        .filter(|&p| free(p) && (!paired || (p % 2 == 1 && free(p + 1))))
                        .map(|p| {
                            let letter = char::from(b'A' + p - 1);
                            (
                                p,
                                if paired {
                                    format!("{letter} + {}", char::from(b'A' + p))
                                } else {
                                    letter.to_string()
                                },
                            )
                        });
                    ui.select("Three-wire port", port, options);
                    adi_options(ui, device);
                }
                Optical { port }
                | Vision { port }
                | AiVision { port }
                | Electromagnet { port }
                | Gps { port, .. }
                | Serial { port, .. }
                | RadioLink { port, .. } => {
                    let options = (1..=21)
                        .filter(|p| {
                            previous.smart_port() == Some(*p)
                                || (!smart.contains(p) && !banks.contains(p))
                        })
                        .map(|p| (p, format!("P{p}")));
                    ui.select("Smart Port", port, options);
                }
            }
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
                    ui.number(heading_deg, Some(0.0..=360.0), "Heading (°)");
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
                _ => {}
            }
            remove = ui.destructive("Remove device");
            changed |= remove || previous != accessory.kind;
        });
        !remove
    });
    changed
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
            ui.number(ticks, Some(1..=u32::MAX), "Ticks per revolution");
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
