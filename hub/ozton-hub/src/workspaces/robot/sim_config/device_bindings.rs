//! Brain, battery, and interactive V5 Smart Port assignments for CAD components.

use ozton_robot::MotorKind;
use ozton_sim_core::{BatteryModelSpec, CadSensorKind, RobotCadBundle};

use super::compact_cad_label;
use crate::{
    theme::Palette,
    workspaces::robot::{RobotInteraction, RobotSelection},
    Form,
};

pub(super) fn select_device(
    ui: &mut Form,
    bundle: &RobotCadBundle,
    interaction: &mut RobotInteraction,
) {
    let total = bundle.constraints.motors.len() + bundle.constraints.sensors.len();
    if total == 0 {
        return;
    }
    let items: Vec<(String, String, &'static str, bool)> = bundle
        .constraints
        .motors
        .iter()
        .map(|m| {
            (
                m.id.clone(),
                m.name.clone(),
                if m.is_5_5w { "5.5W" } else { "11W" },
                true,
            )
        })
        .chain(bundle.constraints.sensors.iter().map(|s| {
            let tag = match s.kind {
                CadSensorKind::Imu => "IMU",
                CadSensorKind::Distance => "DIST",
                CadSensorKind::Rotation => "ROT",
                CadSensorKind::Radio => "RAD",
            };
            (s.id.clone(), s.name.clone(), tag, false)
        }))
        .collect();

    ui.menu("Smart Port devices", |ui| {
        for (index, (id, name, kind_tag, _)) in items.into_iter().enumerate() {
            let port = bundle.hardware.components.get(&id).and_then(|part| part.smart_port)
                .map_or_else(|| "Unwired".into(), |port| format!("P{port:02}"));
            let selected = matches!(&interaction.selection, Some(RobotSelection::CadComponent(current)) if current == &id);
            if ui.action(true, selected, format!("{} · {} · {kind_tag} · {port}", index + 1, ozton_sim_onshape::vex_catalog::part_label(&name))) {
                interaction.selection = Some(RobotSelection::CadComponent(id));
            }
        }
    });
}

pub(super) fn show_port(ui: &mut Form, bundle: &mut RobotCadBundle, id: &str) -> bool {
    let mut edited = false;
    let motor = bundle
        .constraints
        .motors
        .iter()
        .find(|motor| motor.id == id);
    let is_motor = motor.is_some();
    if !is_motor
        && !bundle
            .constraints
            .sensors
            .iter()
            .any(|sensor| sensor.id == id)
    {
        return false;
    }
    let id = id.to_owned();
    ui.card_section("Smart Port", true, |ui| {
        let current_port = bundle
            .hardware
            .components
            .get(&id)
            .and_then(|part| part.smart_port);
        for row_idx in 0..3 {
            ui.row(|ui| {
                for port in 1 + row_idx * 7..=7 + row_idx * 7 {
                    let is_here = current_port == Some(port);
                    let can_use = is_here || bundle.can_wire_cad_port(&id, port);
                    if ui.action(can_use, is_here, format!("{port:02}")) {
                        let next = if is_here { None } else { Some(port) };
                        bundle.wire_cad_component(&id, next);
                        edited = true;
                    }
                }
            });
        }
        if is_motor {
            let current_gs = bundle
                .hardware
                .components
                .get(&id)
                .and_then(|c| c.gearset)
                .or_else(|| {
                    bundle
                        .constraints
                        .motors
                        .iter()
                        .find(|m| m.id == id)
                        .map(|m| m.default_gearset.robot_kind())
                });
            ui.row(|ui| {
                ui.weak("Cartridge");
                for (gs, label) in [
                    (MotorKind::Red, "100"),
                    (MotorKind::Green, "200"),
                    (MotorKind::Blue, "600"),
                    (MotorKind::Exp, "5.5W"),
                ] {
                    if ui.action(true, current_gs == Some(gs), label) {
                        let part =
                            bundle
                                .hardware
                                .components
                                .entry(id.clone())
                                .or_insert_with(|| {
                                    ozton_sim_core::HardwareComponent::unwired_cad(
                                        ozton_robot::DeviceKind::Motor,
                                        Some(gs),
                                    )
                                });
                        part.gearset = Some(gs);
                        edited = true;
                    }
                }
            });
        }
        ui.row(|ui| {
            if current_port.is_some() && ui.button("Unwire") {
                bundle.wire_cad_component(&id, None);
                edited = true;
            }
        });
    });
    edited
}

pub(super) fn brain_and_battery_ui(ui: &mut Form, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    let has_brain = bundle.constraints.detected_brain.is_some();
    let has_battery = bundle.constraints.detected_battery.is_some();
    let missing_required = (!has_brain && !bundle.overrides.include_brain)
        || (!has_battery && !bundle.overrides.include_battery);

    ui.card_section("V5 Brain & Battery", missing_required, |ui| {
        ui.row(|ui| {
            if has_brain {
                ui.colored_label(p.green, "Brain: CAD");
            } else {
                edited |= ui.toggle(&mut bundle.overrides.include_brain, "Mock Brain");
            }
            if has_battery {
                ui.colored_label(p.green, "Battery: CAD");
            } else {
                edited |= ui.toggle(&mut bundle.overrides.include_battery, "Mock Battery");
            }
            if missing_required && ui.primary("Add both") {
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
                "Include VEX mass (+0.380 kg Brain / +0.415 kg Battery)",
            );
        }

        let bat = &mut bundle.overrides.battery_model;
        ui.table("battery_model_grid", |ui| {
            ui.label("Initial charge");
            let mut soc_pct = bat.initial_soc * 100.0;
            if ui.number(&mut soc_pct, Some(0.0..=100.0), "%") {
                bat.initial_soc = (soc_pct / 100.0).clamp(0.0, 1.0);
                edited = true;
            }
            ui.end_row();

            ui.label("Pack capacity");
            edited |= ui.number(&mut bat.capacity_wh, Some(0.1..=50.0), "Wh");
            ui.end_row();

            ui.label("Internal R");
            edited |= ui.number(&mut bat.internal_resistance_ohm, Some(0.0..=1.0), "Ω");
            ui.end_row();

            ui.label("Brownout cutoff");
            edited |= ui.number(&mut bat.cutoff_v, Some(0.0..=12.5), "V");
            ui.end_row();
        });
        if ui.button("Reset battery defaults") {
            *bat = BatteryModelSpec::default();
            edited = true;
        }
    });
    edited
}

pub(super) fn sensor_overrides_ui(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    let rotation_sensors: Vec<_> = bundle
        .constraints
        .sensors
        .iter()
        .filter(|s| s.kind == CadSensorKind::Rotation)
        .collect();
    if rotation_sensors.is_empty() {
        return false;
    }
    let mut edited = false;
    let joints = bundle.constraints.joints.clone();
    ui.card_section(
        format!("Rotation Sensor Shafts ({})", rotation_sensors.len()),
        false,
        |ui| {
            for sensor in &rotation_sensors {
                let existing = bundle.overrides.sensor_overrides.get(&sensor.id).cloned();
                let effective = match existing.as_ref().and_then(|o| o.joint_id.as_ref()) {
                    Some(explicit) => explicit.clone(),
                    None => sensor.auto_revolute_joint_id.clone(),
                };
                let mut selected = effective.clone();
                ui.row(|ui| {
                    ui.label(ozton_sim_onshape::vex_catalog::part_label(&sensor.name));
                    ui.menu(
                        effective
                            .as_deref()
                            .and_then(|jid| joints.iter().find(|j| j.id == jid))
                            .map(|j| compact_cad_label(&j.name))
                            .unwrap_or_else(|| "Unassigned".into()),
                        |ui| {
                            ui.choice(&mut selected, None, "Unassigned");
                            for j in &joints {
                                ui.choice(
                                    &mut selected,
                                    Some(j.id.clone()),
                                    compact_cad_label(&j.name),
                                );
                            }
                        },
                    );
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
        },
    );
    edited
}
