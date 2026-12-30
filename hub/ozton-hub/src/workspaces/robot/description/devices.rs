//! VEXcode-inspired device list and 3-step Add / Edit flow for Ozton devices.
use std::collections::BTreeSet;

use ozton_robot::{self as d, Angle, Device, DeviceKind, Length, MotorKind, Robot};

use super::icons::{device_title, motor_ratio_label};
use crate::Form;
const OZTON_DEVICE_KINDS: [DeviceKind; 5] = [
    DeviceKind::Motor,
    DeviceKind::Rotation,
    DeviceKind::Inertial,
    DeviceKind::Distance,
    DeviceKind::Radio,
];

#[derive(Clone)]
pub(super) enum Wizard {
    PickKind,
    PickPort {
        kind: DeviceKind,
        editing_key: Option<String>,
        draft: Option<Device>,
        label_input: String,
    },
    Configure {
        editing_key: Option<String>,
        port: u8,
        device: Device,
        label_input: String,
    },
}

impl Wizard {
    pub(super) fn edit(key: &str, device: &Device) -> Self {
        Self::Configure {
            editing_key: Some(key.to_owned()),
            port: device.port,
            device: device.clone(),
            label_input: device.display_label(key),
        }
    }
}

fn next_device_name(robot: &Robot, kind: DeviceKind) -> String {
    let prefix = match kind {
        DeviceKind::Motor => "motor",
        DeviceKind::Rotation => "rotation",
        DeviceKind::Inertial => "imu",
        DeviceKind::Distance => "range",
        DeviceKind::Radio => "radio",
    };
    (1..)
        .map(|i| format!("{prefix}_{i}"))
        .find(|name| !robot.devices.contains_key(name))
        .unwrap_or_else(|| format!("{prefix}_new"))
}

fn default_label(kind: DeviceKind, port: u8) -> String {
    format!("{}{port}", device_title(kind))
}

fn slugify(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut prev_underscore = true;
    for ch in input.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !prev_underscore {
            out.push('_');
            prev_underscore = true;
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    out
}

pub(super) fn devices_ui(
    ui: &mut Form,
    r: &mut Robot,
    wizard: &mut Option<Wizard>,
    reserved: Option<&BTreeSet<String>>,
) -> bool {
    if let Some(state) = wizard.take() {
        let (new, changed) = wizard_ui(ui, r, state, reserved);
        *wizard = new;
        return changed;
    }
    if ui.primary("Add device") {
        *wizard = Some(Wizard::PickKind)
    }
    let mut devices: Vec<_> = r
        .devices
        .iter()
        .filter(|(key, _)| !reserved.is_some_and(|ids| ids.contains(*key)))
        .collect();
    devices.sort_by_key(|(_, d)| d.port);
    for (key, device) in devices {
        ui.row(|ui| {
            ui.monospace(format!("{:02}", device.port));
            if ui.button(device.display_label(key)) {
                *wizard = Some(Wizard::edit(key, device));
            }
            ui.weak(device_title(device.kind));
            if let Some(kind) = device.gearset {
                ui.weak(motor_ratio_label(kind).1);
            }
        });
    }
    false
}
fn wizard_ui(
    ui: &mut Form,
    r: &mut Robot,
    state: Wizard,
    reserved: Option<&BTreeSet<String>>,
) -> (Option<Wizard>, bool) {
    let mut changed = false;
    let mut next = Some(state.clone());
    ui.panel(|ui| match state {
        Wizard::PickKind => {
            ui.heading("Add device");
            for kind in OZTON_DEVICE_KINDS {
                ui.weak(super::icons::device_subtitle(kind));
                if ui.button(device_title(kind)) {
                    next = Some(Wizard::PickPort {
                        kind,
                        editing_key: None,
                        draft: None,
                        label_input: String::new(),
                    })
                }
            }
            if ui.button("Cancel") {
                next = None;
            }
        }
        Wizard::PickPort {
            kind,
            editing_key,
            draft,
            label_input,
        } => {
            ui.heading(format!("{} · Select port", device_title(kind)));
            for i in 0..3 {
                ui.row(|ui| {
                    for port in 1 + i * 7..=7 + i * 7 {
                        let taken = r
                            .devices
                            .iter()
                            .any(|(k, d)| Some(k) != editing_key.as_ref() && d.port == port);
                        if ui.enabled_action(!taken, format!("{port:02}")) {
                            let mut device = draft.clone().unwrap_or(Device {
                                port,
                                kind,
                                gearset: (kind == DeviceKind::Motor).then_some(MotorKind::Blue),
                                reversed: false,
                                label: None,
                                mount: None,
                            });
                            device.port = port;
                            let label = if label_input.trim().is_empty() {
                                default_label(kind, port)
                            } else {
                                label_input.clone()
                            };
                            next = Some(Wizard::Configure {
                                editing_key: editing_key.clone(),
                                port,
                                device,
                                label_input: label,
                            });
                        }
                    }
                });
            }
            if ui.button("Back") {
                next = Some(if let Some(device) = draft {
                    Wizard::Configure {
                        editing_key,
                        port: device.port,
                        device,
                        label_input,
                    }
                } else {
                    Wizard::PickKind
                });
            }
            if ui.button("Cancel") {
                next = None;
            }
        }
        Wizard::Configure {
            editing_key,
            port,
            mut device,
            mut label_input,
        } => {
            let mut back_to_port = false;

            ui.heading(device_title(device.kind));
            ui.text(&mut label_input, &default_label(device.kind, port));
            if ui.button(format!("Port {port}")) {
                back_to_port = true;
            }
            let mut should_commit = false;
            let mut should_remove = false;
            let mut go_back = false;
            let mut cancel = false;

            if device.kind == DeviceKind::Motor {
                ui.strong("Gear cartridge");
                ui.row(|ui| {
                    for kind in [
                        MotorKind::Red,
                        MotorKind::Green,
                        MotorKind::Blue,
                        MotorKind::Exp,
                    ] {
                        let (ratio, rpm) = motor_ratio_label(kind);
                        ui.choice(&mut device.gearset, Some(kind), format!("{ratio} · {rpm}"));
                    }
                });
            }
            if matches!(device.kind, DeviceKind::Motor | DeviceKind::Rotation) {
                ui.row(|ui| {
                    ui.choice(&mut device.reversed, false, "Normal");
                    ui.choice(&mut device.reversed, true, "Reverse");
                });
            }

            let mut mounted = device.mount.is_some();
            if ui.toggle(&mut mounted, "Surveyed mount") {
                device.mount = mounted.then_some(d::Mount {
                    right: Length::In(0.0),
                    forward: Length::In(0.0),
                    up: Length::In(0.0),
                    yaw: Angle::Deg(0.0),
                });
            }
            if let Some(m) = &mut device.mount {
                let mut pos = [m.right, m.forward, m.up];
                if ui.vec3_length("Mount (X, Y, Z)", &mut pos, ["X", "Y", "Z"]) {
                    [m.right, m.forward, m.up] = pos;
                }
                ui.angle_field("Yaw (CCW)", &mut m.yaw);
            }

            ui.separator();
            ui.row(|ui| {
                if ui.button("< Back") {
                    go_back = true;
                }
                if editing_key.is_some() && ui.button("Remove") {
                    should_remove = true;
                }
                ui.row(|ui| {
                    if ui.primary("Done") {
                        should_commit = true;
                    }
                    if ui.button("Cancel") {
                        cancel = true;
                    }
                });
            });

            if should_remove {
                if let Some(key) = editing_key {
                    r.devices.remove(&key);
                    if let Some(wiring) = &mut r.wiring {
                        wiring.devices.remove(&key);
                    }
                    changed = true;
                }
                next = None;
            } else if should_commit {
                let trimmed = label_input.trim();
                device.port = port;
                device.label = (!trimmed.is_empty()).then(|| trimmed.to_owned());
                let key = editing_key.unwrap_or_else(|| {
                    if let Some(reserved) = reserved {
                        let mut number = 1;
                        loop {
                            let id = format!("surveyed:{number}");
                            if !reserved.contains(&id) && !r.devices.contains_key(&id) {
                                return id;
                            }
                            number += 1;
                        }
                    }
                    let base = slugify(trimmed);
                    if !base.is_empty() && !r.devices.contains_key(&base) {
                        base
                    } else {
                        next_device_name(r, device.kind)
                    }
                });
                if let Some(wiring) = &mut r.wiring {
                    wiring.suggest(&key, &device);
                }
                r.devices.insert(key, device);
                changed = true;
                next = None;
            } else if back_to_port || go_back {
                next = Some(Wizard::PickPort {
                    kind: device.kind,
                    editing_key,
                    draft: Some(device),
                    label_input,
                });
            } else if cancel {
                next = None;
            } else {
                next = Some(Wizard::Configure {
                    editing_key,
                    port,
                    device,
                    label_input,
                });
            }
        }
    });

    (next, changed)
}
