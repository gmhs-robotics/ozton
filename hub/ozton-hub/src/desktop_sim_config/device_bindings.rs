//! Brain, battery, and direct V5 Smart Port assignments for CAD components.

use ozton_sim_core::{BatteryModelSpec, CadSensorKind, RobotCadBundle};

use super::compact_cad_label;
use crate::{theme::Palette, Form};

pub(super) fn show(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    p: Palette,
) -> bool {
    let mut edited = false;
    edited |= brain_and_battery_ui(ui, bundle, p);
    edited |= port_wiring_ui(ui, bundle);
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

fn port_wiring_ui(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    let mut changes = Vec::new();
    ui.section("Brain Smart Ports", true, |ui| {
        ui.table("cad_ports", |ui| {
            let components = bundle.constraints.motors.iter().map(|motor| (&motor.id, &motor.name))
                .chain(bundle.constraints.sensors.iter().map(|sensor| (&sensor.id, &sensor.name)));
            for (id, name) in components {
                let original = bundle.hardware.components.get(id).and_then(|part| part.smart_port);
                let mut selected = original;
                let label = original.map_or_else(|| "Unwired".into(), |port| format!("Port {port}"));
                ui.label(compact_cad_label(name));
                ui.menu(label, |ui| {
                    ui.choice(&mut selected, None, "Unwired");
                    for port in 1..=21 {
                        if bundle.can_wire_cad_port(id, port) {
                            ui.choice(&mut selected, Some(port), format!("Port {port}"));
                        }
                    }
                });
                ui.end_row();
                if selected != original {
                    changes.push((id.clone(), selected));
                }
            }
        });
    });
    let edited = !changes.is_empty();
    for (id, port) in changes {
        bundle.wire_cad_component(&id, port);
    }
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
