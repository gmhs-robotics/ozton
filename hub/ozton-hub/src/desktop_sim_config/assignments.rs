//! Manual overrides for motor -> revolute mate assignments, explicit gear relations,
//! and wheel / omniwheel roller friction surfaces.

use ozton_sim_core::{
    GearRelationOverride, MotorGearset, RobotCadBundle, WheelFrictionOverride, WheelSurfaceKind,
};

use super::compact_cad_label;
use crate::{theme::Palette, Form};

pub(super) fn show(ui: &mut Form, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    edited |= motor_assignments_ui(ui, bundle, p);
    edited |= gear_relations_ui(ui, bundle);
    edited |= wheel_friction_ui(ui, bundle);
    edited
}

fn motor_assignments_ui(ui: &mut Form, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    let header = format!(
        "Motor → Revolute Mate Assignments ({})",
        bundle.constraints.motors.len()
    );
    ui.section(header,true,|ui| {
            ui.label(
                "Auto-detection only assigns a motor when a part is directly mated to it with a Revolute mate. Override any assignment below.",
            );
            let joints = bundle.constraints.joints.clone();
            let joint_label = |jid: &str| -> String {
                joints
                    .iter()
                    .find(|j| j.id == jid)
                    .map(|j| compact_cad_label(&j.name))
                    .unwrap_or_else(|| jid.to_owned())
            };

            ui.stack(|ui| {
            ui.table("motor_revolute_overrides_grid",|ui| {
                    ui.strong("CAD Motor");
                    ui.strong("Src");
                    ui.strong("Revolute Mate");
                    ui.strong("Gear");
                    ui.strong("Rev");
                    ui.strong("");
                    ui.end_row();

                    for motor in &bundle.constraints.motors {
                        let existing = bundle.overrides.motor_assignments.get(&motor.id).cloned();
                        let is_manual_joint = existing
                            .as_ref()
                            .is_some_and(|o| o.joint_id.is_some());
                        let effective_joint = match existing.as_ref().and_then(|o| o.joint_id.as_ref()) {
                            Some(explicit) => explicit.clone(),
                            None => motor.auto_revolute_joint_id.clone(),
                        };
                        let mut selected_joint = effective_joint.clone();
                        let mut gearset = bundle.hardware.components.get(&motor.id)
                            .and_then(|part| part.gearset)
                            .map(MotorGearset::from_robot_kind)
                            .unwrap_or(motor.default_gearset);
                        let mut reversed = existing
                            .as_ref()
                            .and_then(|o| o.reversed)
                            .unwrap_or(false);

                        let watt = if motor.is_5_5w { "5.5W" } else { "11W" };
                        ui.weak(watt);
                        ui.label(compact_cad_label(&motor.name))
                            ;

                        let (badge, col) = if is_manual_joint {
                            ("Manual", p.yellow)
                        } else if effective_joint.is_some() {
                            ("Auto", p.green)
                        } else {
                            ("None", p.red)
                        };
                        ui.colored_label(col, badge);

                        let selected_text = selected_joint
                            .as_deref()
                            .map(joint_label)
                            .unwrap_or_else(|| "Unassigned".into());
                        ui.menu(selected_text,|ui| {
                                ui.choice(&mut selected_joint, None, "Unassigned");
                                for j in &joints {
                                    ui.choice(
                                        &mut selected_joint,
                                        Some(j.id.clone()),
                                        compact_cad_label(&j.name),
                                    );
                                }
                            });

                        let prev_gearset = gearset;
                        ui.menu(gearset_label(gearset),|ui| {
                                for gs in [
                                    MotorGearset::Red,
                                    MotorGearset::Green,
                                    MotorGearset::Blue,
                                    MotorGearset::Exp,
                                ] {
                                    ui.choice(&mut gearset, gs, gearset_label(gs));
                                }
                            });

                        let prev_rev = reversed;
                        ui.toggle(&mut reversed, "");

                        if selected_joint != effective_joint {
                            let entry = bundle
                                .overrides
                                .motor_assignments
                                .entry(motor.id.clone())
                                .or_default();
                            entry.joint_id = Some(selected_joint);
                            edited = true;
                        }
                        if gearset != prev_gearset {
                            let part = bundle.hardware.components.entry(motor.id.clone()).or_insert_with(|| {
                                ozton_sim_core::HardwareComponent::unwired_cad(ozton_robot::DeviceKind::Motor, None)
                            });
                            part.gearset = Some(gearset.robot_kind());
                            edited = true;
                        }
                        if reversed != prev_rev {
                            let entry = bundle
                                .overrides
                                .motor_assignments
                                .entry(motor.id.clone())
                                .or_default();
                            entry.reversed = Some(reversed);
                            edited = true;
                        }

                        let has_override = bundle.overrides.motor_assignments.contains_key(&motor.id);
                        if ui.enabled_action(has_override,"Reset")
                        {
                            bundle.overrides.motor_assignments.remove(&motor.id);
                            edited = true;
                        }
                        ui.end_row();
                    }
                });
                });
        });
    edited
}

fn gear_relations_ui(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    let mut edited = false;
    let header = format!(
        "Explicit Gear Relations ({})",
        bundle.constraints.gear_relations.len()
    );
    ui.section(header,false,|ui| {
            ui.label(
                "Imported verbatim from Onshape GEAR mate relations. Override ratio, direction, or active state below.",
            );
            ui.table("gear_relations_override_grid",|ui| {
                    ui.strong("Relation");
                    ui.strong("On");
                    ui.strong("Ratio (B/A)");
                    ui.strong("Reverse");
                    ui.strong("");
                    ui.end_row();

                    for rel in &bundle.constraints.gear_relations {
                        let ov = bundle.overrides.gear_relations.get(&rel.id).cloned();
                        let mut active = !ov.as_ref().is_some_and(|o| o.disabled);
                        let mut ratio = ov
                            .as_ref()
                            .and_then(|o| o.ratio_b_per_a)
                            .unwrap_or(rel.ratio_b_per_a);
                        let mut rev = ov
                            .as_ref()
                            .and_then(|o| o.reverse_direction)
                            .unwrap_or(rel.reverse_direction);

                        ui.label(compact_cad_label(&rel.name))
                            ;
                        let active_changed = ui.toggle(&mut active, "");
                        let ratio_changed = ui.number(&mut ratio,Some(0.05..=20.0),"");
                        let rev_changed = ui.toggle(&mut rev, "");

                        if active_changed || ratio_changed || rev_changed {
                            bundle.overrides.gear_relations.insert(
                                rel.id.clone(),
                                GearRelationOverride {
                                    ratio_b_per_a: Some(ratio),
                                    reverse_direction: Some(rev),
                                    disabled: !active,
                                },
                            );
                            edited = true;
                        }
                        let has_ov = bundle.overrides.gear_relations.contains_key(&rel.id);
                        if ui.enabled_action(has_ov,"Reset")
                        {
                            bundle.overrides.gear_relations.remove(&rel.id);
                            edited = true;
                        }
                        ui.end_row();
                    }
                });
        });
    edited
}

fn wheel_friction_ui(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    let mut edited = false;
    let header = format!(
        "Wheel & Omniwheel Roller Friction ({})",
        bundle.constraints.wheels.len()
    );
    ui.section(header,false,|ui| {
            ui.label(
                "Omni wheels model low lateral roller friction while preserving longitudinal drive grip.",
            );
            ui.table("wheel_friction_override_grid",|ui| {
                    ui.strong("Wheel");
                    ui.strong("Type");
                    ui.strong("μ_long");
                    ui.strong("μ_lat");
                    ui.strong("");
                    ui.end_row();

                    for wheel in &bundle.constraints.wheels {
                        let ov = bundle.overrides.wheel_friction.get(&wheel.body_id).cloned();
                        let mut kind = ov.as_ref().and_then(|o| o.kind).unwrap_or(wheel.default_kind);
                        let params = bundle.overrides.physics.unwrap_or_default();
                        let mut mu_long = ov.as_ref().and_then(|o| o.mu_long).unwrap_or(params.mu_long_peak);
                        let mut mu_lat = ov.as_ref().and_then(|o| o.mu_lat).unwrap_or(
                            if kind == WheelSurfaceKind::Omni { params.mu_lat_omni } else { params.mu_lat_traction },
                        );

                        ui.label(format!(
                            "{} ({:.2}\")",
                            compact_cad_label(&wheel.name),
                            wheel.radius_m * 2.0 / 0.0254
                        ))
                        ;
                        let prev_kind = kind;
                        ui.menu(wheel_kind_label(kind),|ui| {
                                ui.choice(&mut kind, WheelSurfaceKind::Omni, "Omni");
                                ui.choice(&mut kind, WheelSurfaceKind::Traction, "Traction");
                            });
                        let long_changed = ui.number(&mut mu_long,Some(0.05..=2.0),"");
                        let lat_changed = ui.number(&mut mu_lat,Some(0.01..=2.0),"");

                        if kind != prev_kind || long_changed || lat_changed {
                            bundle.overrides.wheel_friction.insert(
                                wheel.body_id.clone(),
                                WheelFrictionOverride {
                                    kind: Some(kind),
                                    mu_long: long_changed
                                        .then_some(mu_long)
                                        .or_else(|| ov.as_ref().and_then(|o| o.mu_long)),
                                    mu_lat: lat_changed
                                        .then_some(mu_lat)
                                        .or_else(|| ov.as_ref().and_then(|o| o.mu_lat)),
                                },
                            );
                            edited = true;
                        }
                        let has_ov = bundle.overrides.wheel_friction.contains_key(&wheel.body_id);
                        if ui.enabled_action(has_ov,"Reset")
                        {
                            bundle.overrides.wheel_friction.remove(&wheel.body_id);
                            edited = true;
                        }
                        ui.end_row();
                    }
                });
        });
    edited
}

fn gearset_label(gs: MotorGearset) -> &'static str {
    match gs {
        MotorGearset::Red => "Red (100)",
        MotorGearset::Green => "Green (200)",
        MotorGearset::Blue => "Blue (600)",
        MotorGearset::Exp => "5.5W (200)",
    }
}

fn wheel_kind_label(kind: WheelSurfaceKind) -> &'static str {
    match kind {
        WheelSurfaceKind::Omni => "Omni",
        WheelSurfaceKind::Traction => "Traction",
    }
}
