//! Mandatory Brain & Battery setup (real CAD or additional) and Brain Smart Port wiring
//! (`robot.yaml`). Wires are never modeled in CAD.

use std::collections::BTreeMap;

use ozton_robot::{DeviceKind, Robot};
use ozton_sim_core::{BatteryModelSpec, CadSensorKind, RobotCadBundle};

use super::compact_cad_label;
use crate::{theme::Palette, Form};

pub(super) fn show(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    hardware: Option<&Robot>,
    p: Palette,
) -> bool {
    let mut edited = false;
    edited |= brain_and_battery_ui(ui, bundle, p);
    edited |= port_wiring_ui(ui, bundle, hardware, p);
    edited |= sensor_overrides_ui(ui, bundle);
    edited
}

fn brain_and_battery_ui(ui: &mut Form, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    let has_brain = bundle.constraints.detected_brain.is_some();
    let has_battery = bundle.constraints.detected_battery.is_some();
    let missing_required = (!has_brain && !bundle.overrides.include_brain)
        || (!has_battery && !bundle.overrides.include_battery);

    ui.section("V5 Brain & Battery (Required)", missing_required, |ui| {
        ui.row(|ui| {
            if has_brain {
                ui.colored_label(p.green, "V5 Brain: Detected in CAD");
            } else {
                edited |= ui.toggle(
                    &mut bundle.overrides.include_brain,
                    "Add V5 Brain (not in CAD)",
                );
            }
            ui.separator();
            if has_battery {
                ui.colored_label(p.green, "V5 Battery: Detected in CAD");
            } else {
                edited |= ui.toggle(
                    &mut bundle.overrides.include_battery,
                    "Add V5 Battery (not in CAD)",
                );
            }
            if missing_required && ui.button("Add Brain & Battery") {
                if !has_brain {
                    bundle.overrides.include_brain = true;
                }
                if !has_battery {
                    bundle.overrides.include_battery = true;
                }
                edited = true;
            }
        });

        if (!has_brain && bundle.overrides.include_brain)
            || (!has_battery && bundle.overrides.include_battery)
        {
            edited |= ui.toggle(
                &mut bundle.overrides.include_device_mass,
                "Include real VEX mass for Brain (+0.380 kg) & Battery (+0.415 kg)",
            );
        }

        let bat = &mut bundle.overrides.battery_model;

        ui.table("battery_model_grid", |ui| {
            ui.label("Initial Charge");
            let mut soc_pct = bat.initial_soc * 100.0;
            if ui.number(&mut soc_pct, Some(0.0..=100.0), " %") {
                bat.initial_soc = (soc_pct / 100.0).clamp(0.0, 1.0);
                edited = true;
            }
            ui.end_row();

            ui.label("Pack Capacity");
            edited |= ui.number(&mut bat.capacity_wh, Some(0.1..=50.0), " Wh");
            ui.end_row();

            ui.label("Internal Resistance");
            edited |= ui.number(&mut bat.internal_resistance_ohm, Some(0.0..=1.0), " Ω");
            ui.end_row();

            ui.label("Brownout Cutoff");
            edited |= ui.number(&mut bat.cutoff_v, Some(0.0..=12.5), " V");
            ui.end_row();
        });
        if ui.button("Reset Battery Defaults") {
            *bat = BatteryModelSpec::default();
            edited = true;
        }
    });
    edited
}

fn port_wiring_ui(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    hardware: Option<&Robot>,
    p: Palette,
) -> bool {
    let mut edited = false;
    ui.section("Brain Port Wiring (robot.yaml)",true,|ui| {
            ui.label(
                "Wires are never modeled in CAD. Assign each CAD motor or sensor to its V5 Smart Port in robot.yaml.",
            );
            let Some(hardware) = hardware else {
                ui.colored_label(
                    p.dim,
                    "Create or open robot.yaml in Hardware to wire CAD components to V5 Smart Ports.",
                );
                return;
            };
            ui.table("cad_device_bindings",|ui| {
                    for motor in &bundle.constraints.motors {
                        edited |= row(
                            ui,
                            &motor.id,
                            &motor.name,
                            DeviceKind::Motor,
                            hardware,
                            &mut bundle.overrides.device_bindings,
                        );
                    }
                    for sensor in &bundle.constraints.sensors {
                        let kind = match sensor.kind {
                            CadSensorKind::Radio => DeviceKind::Radio,
                            CadSensorKind::Imu => DeviceKind::Inertial,
                            CadSensorKind::Distance => DeviceKind::Distance,
                            CadSensorKind::Rotation => DeviceKind::Rotation,
                        };
                        edited |= row(
                            ui,
                            &sensor.id,
                            &sensor.name,
                            kind,
                            hardware,
                            &mut bundle.overrides.device_bindings,
                        );
                    }
                });
        });
    edited
}

fn sensor_overrides_ui(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    if bundle.constraints.sensors.is_empty() {
        return false;
    }
    let mut edited = false;
    let joints = bundle.constraints.joints.clone();
    ui.section(format!(
        "Sensor Overrides ({})",
        bundle.constraints.sensors.len()
    ),false,|ui| {
        ui.label(
            "Override Rotation sensor revolute mates (shared motor+sensor shafts supported) or Distance laser emission origins.",
        );
        for sensor in &bundle.constraints.sensors {
            if sensor.kind == CadSensorKind::Rotation {
                let existing = bundle.overrides.sensor_overrides.get(&sensor.id).cloned();
                let effective = match existing.as_ref().and_then(|o| o.joint_id.as_ref()) {
                    Some(explicit) => explicit.clone(),
                    None => sensor.auto_revolute_joint_id.clone(),
                };
                let mut selected = effective.clone();
                ui.row(|ui| {
                    ui.label(&sensor.name);
                    ui.menu(effective.as_deref().unwrap_or("Unassigned"),|ui| {
                            ui.choice(&mut selected, None, "Unassigned");
                            for j in &joints {
                                ui.choice(
                                    &mut selected,
                                    Some(j.id.clone()),
                                    format!("{} ({})", j.name, j.id),
                                );
                            }
                        });
                });
                if selected != effective {
                    let entry = bundle
                        .overrides
                        .sensor_overrides
                        .entry(sensor.id.clone())
                        .or_default();
                    entry.joint_id = Some(selected);
                    edited = true;
                }
            }
        }
    });
    edited
}

fn row(
    ui: &mut Form,
    id: &str,
    component: &str,
    kind: DeviceKind,
    hardware: &Robot,
    bindings: &mut BTreeMap<String, String>,
) -> bool {
    let mut bound = bindings.get(id).cloned();
    let label = bound.as_ref().map_or_else(
        || "Unwired (auto port)".into(),
        |key| match hardware.devices.get(key) {
            Some(device) => format!("{} · port {}", device.display_label(key), device.port),
            None => format!("Missing device '{key}'"),
        },
    );
    ui.label(compact_cad_label(component));
    let original = bound.clone();
    ui.menu(label, |ui| {
        ui.choice(&mut bound, None, "Unwired (auto port)");
        for (key, device) in &hardware.devices {
            if device.kind == kind
                && !bindings
                    .iter()
                    .any(|(owner, used)| owner != id && used == key)
            {
                ui.choice(
                    &mut bound,
                    Some(key.clone()),
                    format!("{} · port {}", device.display_label(key), device.port),
                );
            }
        }
    });
    ui.end_row();
    if bound != original {
        if let Some(key) = bound {
            bindings.insert(id.to_owned(), key);
        } else {
            bindings.remove(id);
        }
        return true;
    }
    false
}
