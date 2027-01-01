//! Brain, battery, and interactive V5 Smart Port assignments for CAD components.

use ozton_robot::MotorKind;
use ozton_robot_model::{BatteryModelSpec, CadSensorKind, RobotCadBundle};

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

    for (motors, title) in [(true, "Motors"), (false, "Sensors")] {
        let mut devices: Vec<_> = items.iter().filter(|item| item.3 == motors).collect();
        if devices.is_empty() {
            continue;
        }
        devices.sort_by_key(|item| {
            bundle
                .hardware
                .components
                .get(&item.0)
                .and_then(|p| p.smart_port)
        });
        ui.scope(title, |ui| {
            ui.section(format!("{title} · {}", devices.len()), true, |ui| {
                ui.item_list(|ui| {
                    for (id, name, kind, _) in devices {
                        let part = bundle.hardware.components.get(id);
                        let port = part
                            .and_then(|part| part.smart_port)
                            .map_or_else(|| "Unwired".into(), |port| format!("P{port:02}"));
                        let label = part
                            .and_then(|part| part.label.clone())
                            .unwrap_or_else(|| ozton_onshape_import::vex_catalog::part_label(name));
                        if ui.scope(id, |ui| {
                            ui.item(&label, &format!("{kind} · {port}"), "plug")
                        }) {
                            interaction.selection = Some(RobotSelection::CadComponent(id.clone()));
                        }
                    }
                });
            });
        });
    }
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
                    let can_use = is_here || bundle.can_assign_cad_port(&id, port);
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
                                    ozton_robot_model::HardwareComponent::unwired_cad(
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
        if let Some(part) = bundle.hardware.components.get_mut(&id) {
            if matches!(
                part.kind,
                ozton_robot::DeviceKind::Motor | ozton_robot::DeviceKind::Rotation
            ) {
                edited |= ui.toggle(&mut part.reversed, "Reverse in firmware");
            }
            let mut label = part.label.clone().unwrap_or_default();
            ui.label("Display label");
            if ui.text(&mut label, "Use device name") {
                part.label = (!label.trim().is_empty()).then_some(label);
                edited = true;
            }
        }
        ui.row(|ui| {
            if current_port.is_some() && ui.button("Unwire") {
                bundle.wire_cad_component(&id, None);
                edited = true;
            }
        });
    });
    if let Some(wiring) = bundle
        .hardware
        .wiring
        .as_mut()
        .filter(|w| w.devices.contains_key(&id))
    {
        let mut detach = false;
        ui.card_section("Rust field", true, |ui| {
            edited |= super::super::wiring::edit_device(ui, wiring, &id);
            ui.collapsing("Replace CAD occurrence", |ui| {
                ui.weak("Save and reimport, then assign this port to the replacement part.");
                detach = ui.button("Detach for reimport");
            });
        });
        if detach {
            bundle.detach_for_reimport(&id);
            edited = true;
        }
    }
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
            edited |= ui.number(
                &mut bat.capacity_wh,
                Some(0.0_f64.next_up()..=f64::MAX),
                "Wh",
            );
            ui.end_row();

            ui.label("Internal R");
            edited |= ui.number(&mut bat.internal_resistance_ohm, Some(0.0..=f64::MAX), "Ω");
            ui.end_row();

            ui.label("Brownout cutoff");
            edited |= ui.number(&mut bat.cutoff_v, Some(0.0..=f64::MAX), "V");
            ui.end_row();
        });
        if ui.button("Reset battery defaults") {
            *bat = BatteryModelSpec::default();
            edited = true;
        }
    });
    edited
}
