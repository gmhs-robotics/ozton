//! Mandatory Brain & Battery setup (real CAD or virtual/mock) and Brain Smart Port wiring
//! (`robot.yaml`). Wires are never modeled in CAD.

use std::collections::BTreeMap;

use eframe::egui as eg;
use ozton_robot::{DeviceKind, Robot};
use ozton_sim_core::{BatteryModelSpec, CadSensorKind, RobotCadBundle};

use super::compact_cad_label;
use crate::theme::Palette;

pub(super) fn show(
    ui: &mut eg::Ui,
    bundle: &mut RobotCadBundle,
    hardware: Option<&Robot>,
    p: Palette,
) -> bool {
    let mut edited = false;
    edited |= brain_and_battery_ui(ui, bundle, p);
    edited |= port_wiring_ui(ui, bundle, hardware, p);
    edited |= sensor_overrides_ui(ui, bundle, p);
    edited
}

fn brain_and_battery_ui(ui: &mut eg::Ui, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    let has_brain = bundle.constraints.detected_brain.is_some();
    let has_battery = bundle.constraints.detected_battery.is_some();
    let missing_required = (!has_brain && !bundle.overrides.mock_brain)
        || (!has_battery && !bundle.overrides.mock_battery);

    eg::CollapsingHeader::new("V5 Brain & Battery (Required)")
        .default_open(missing_required)
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if has_brain {
                    ui.colored_label(p.green, "V5 Brain: Detected in CAD");
                } else {
                    edited |= ui
                        .checkbox(
                            &mut bundle.overrides.mock_brain,
                            "Mock V5 Brain (not in CAD)",
                        )
                        .changed();
                }
                ui.separator();
                if has_battery {
                    ui.colored_label(p.green, "V5 Battery: Detected in CAD");
                } else {
                    edited |= ui
                        .checkbox(
                            &mut bundle.overrides.mock_battery,
                            "Mock V5 Battery (not in CAD)",
                        )
                        .changed();
                }
                if missing_required && ui.small_button("Enable Mock Brain & Battery").clicked() {
                    if !has_brain {
                        bundle.overrides.mock_brain = true;
                    }
                    if !has_battery {
                        bundle.overrides.mock_battery = true;
                    }
                    edited = true;
                }
            });

            if (!has_brain && bundle.overrides.mock_brain)
                || (!has_battery && bundle.overrides.mock_battery)
            {
                edited |= ui
                    .checkbox(
                        &mut bundle.overrides.include_mock_component_mass,
                        "Include real VEX mass for Mock Brain (+0.380 kg) & Battery (+0.415 kg)",
                    )
                    .changed();
            }

            let bat = &mut bundle.overrides.battery_model;
            ui.add_space(4.0);
            eg::Grid::new("battery_model_grid")
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Initial Charge");
                    let mut soc_pct = bat.initial_soc * 100.0;
                    if ui
                        .add(
                            eg::DragValue::new(&mut soc_pct)
                                .speed(1.0)
                                .range(0.0..=100.0)
                                .suffix(" %")
                                .fixed_decimals(1),
                        )
                        .changed()
                    {
                        bat.initial_soc = (soc_pct / 100.0).clamp(0.0, 1.0);
                        edited = true;
                    }
                    ui.end_row();

                    ui.label("Pack Capacity");
                    edited |= ui
                        .add(
                            eg::DragValue::new(&mut bat.capacity_wh)
                                .speed(0.1)
                                .range(0.1..=50.0)
                                .suffix(" Wh")
                                .fixed_decimals(2),
                        )
                        .changed();
                    ui.end_row();

                    ui.label("Internal Resistance");
                    edited |= ui
                        .add(
                            eg::DragValue::new(&mut bat.internal_resistance_ohm)
                                .speed(0.005)
                                .range(0.0..=1.0)
                                .suffix(" Ω")
                                .fixed_decimals(3),
                        )
                        .changed();
                    ui.end_row();

                    ui.label("Brownout Cutoff");
                    edited |= ui
                        .add(
                            eg::DragValue::new(&mut bat.cutoff_v)
                                .speed(0.1)
                                .range(0.0..=12.5)
                                .suffix(" V")
                                .fixed_decimals(2),
                        )
                        .changed();
                    ui.end_row();
                });
            if ui.small_button("Reset Battery Defaults").clicked() {
                *bat = BatteryModelSpec::default();
                edited = true;
            }
        });
    edited
}

fn port_wiring_ui(
    ui: &mut eg::Ui,
    bundle: &mut RobotCadBundle,
    hardware: Option<&Robot>,
    p: Palette,
) -> bool {
    let mut edited = false;
    eg::CollapsingHeader::new("Brain Port Wiring (robot.yaml)")
        .default_open(true)
        .show(ui, |ui| {
            ui.label(
                eg::RichText::new(
                    "Wires are never modeled in CAD. Assign each CAD motor or sensor to its V5 Smart Port in robot.yaml.",
                )
                .small()
                .color(p.dim),
            );
            let Some(hardware) = hardware else {
                ui.colored_label(
                    p.dim,
                    "Create or open robot.yaml in Hardware to wire CAD components to V5 Smart Ports.",
                );
                return;
            };
            eg::Grid::new("cad_device_bindings")
                .striped(true)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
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

fn sensor_overrides_ui(ui: &mut eg::Ui, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    if bundle.constraints.sensors.is_empty() {
        return false;
    }
    let mut edited = false;
    let joints = bundle.constraints.joints.clone();
    eg::CollapsingHeader::new(format!(
        "Sensor Overrides ({})",
        bundle.constraints.sensors.len()
    ))
    .show(ui, |ui| {
        ui.label(
            eg::RichText::new(
                "Override Rotation sensor revolute mates (shared motor+sensor shafts supported) or Distance laser emission origins.",
            )
            .small()
            .color(p.dim),
        );
        for sensor in &bundle.constraints.sensors {
            if sensor.kind == CadSensorKind::Rotation {
                let existing = bundle.overrides.sensor_overrides.get(&sensor.id).cloned();
                let effective = match existing.as_ref().and_then(|o| o.joint_id.as_ref()) {
                    Some(explicit) => explicit.clone(),
                    None => sensor.auto_revolute_joint_id.clone(),
                };
                let mut selected = effective.clone();
                ui.horizontal(|ui| {
                    ui.label(&sensor.name);
                    eg::ComboBox::from_id_salt(("rot_sensor_joint", &sensor.id))
                        .selected_text(selected.as_deref().unwrap_or("Unassigned"))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut selected, None, "Unassigned");
                            for j in &joints {
                                ui.selectable_value(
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
    ui: &mut eg::Ui,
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
    ui.label(compact_cad_label(component))
        .on_hover_text(component);
    let original = bound.clone();
    eg::ComboBox::from_id_salt(("wiring", id))
        .width(155.0)
        .selected_text(label)
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut bound, None, "Unwired (auto port)");
            for (key, device) in &hardware.devices {
                if device.kind == kind
                    && !bindings
                        .iter()
                        .any(|(owner, used)| owner != id && used == key)
                {
                    ui.selectable_value(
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
