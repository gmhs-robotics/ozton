//! Manual overrides for motor -> revolute mate assignments, explicit gear relations,
//! and wheel / omniwheel roller friction surfaces.

use ozton_robot_model::RobotCadBundle;

pub(super) mod treads {
    use ozton_onshape_import::vex_catalog::part_label;
    use ozton_robot_model::{
        components::wheel::FlexWheel, RobotCadBundle, WheelFrictionOverride, WheelSurfaceKind,
    };

    use super::Form;

    pub(in crate::workspaces::robot::sim_config) fn wheel_friction_ui(
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        occurrence: Option<&[String]>,
    ) -> bool {
        let mut edited = false;
        let header = occurrence.map_or_else(
            || format!("Wheel Treads ({})", bundle.constraints.wheels.len()),
            |_| "Wheel tread".into(),
        );
        ui.section(header, occurrence.is_some(), |ui| {
            ui.label("Wheel grip comes from the tread material and the surface it contacts.");
            if bundle.constraints.wheels.iter().any(|wheel| wheel.is_flex_wheel()) {
                ui.label("Flex and compression wheels accept 20–80 Shore A. Reset restores the CAD value. Wheels without a hardness stay rigid.");
            }
            ui.table("wheel_friction_override_grid", |ui| {
                ui.strong("Wheel");
                ui.strong("Type or Shore A");
                ui.strong("");
                ui.end_row();

                for (index, wheel) in bundle.constraints.wheels.iter().enumerate() {
                    if occurrence.is_some_and(|path| path != wheel.occurrence) {
                        continue;
                    }
                    if wheel.is_flex_wheel() {
                        ui.label(format!("{} · {}", index + 1, part_label(&wheel.name)));
                        let key = FlexWheel::key(&wheel.occurrence);
                        let profiles = &mut bundle.overrides.components.flex_wheels;
                        if let Some(mut flex) = profiles.get(&key).copied().or_else(|| wheel.flex_wheel()) {
                            if ui.number(&mut flex.shore_a, Some(FlexWheel::RANGE), "A") {
                                flex.rubber_volume_m3 = None;
                                profiles.insert(key.clone(), flex);
                                edited = true;
                            }
                        } else {
                            ui.menu("Set hardness", |ui| {
                                for shore_a in [30,40,45,60] {
                                    if ui.choice(&mut None, Some(shore_a), format!("{shore_a}A")) {
                                        profiles.insert(key.clone(), FlexWheel {shore_a, rubber_volume_m3: None, pads: None});
                                        edited = true;
                                    }
                                }
                            });
                        }
                        if ui.enabled_action(profiles.contains_key(&key), "Reset") {
                            profiles.remove(&key);
                            edited = true;
                        }
                        ui.end_row();
                        continue;
                    }
                    let ov = bundle.overrides.wheel_friction.get(&wheel.body_id).cloned();
                    let mut kind = ov
                        .as_ref()
                        .and_then(|o| o.kind)
                        .unwrap_or(wheel.default_kind);
                    ui.label(format!(
                        "{} ({:.2}\")",
                        part_label(&wheel.name),
                        wheel.radius_m * 2.0 / 0.0254
                    ));
                    let prev_kind = kind;
                    ui.menu(wheel_kind_label(kind), |ui| {
                        ui.choice(&mut kind, WheelSurfaceKind::Omni, "Omni");
                        ui.choice(&mut kind, WheelSurfaceKind::Traction, "Traction");
                    });
                    if kind != prev_kind {
                        bundle.overrides.wheel_friction.insert(
                            wheel.body_id.clone(),
                            WheelFrictionOverride { kind: Some(kind) },
                        );
                        edited = true;
                    }
                    let has_ov = bundle.overrides.wheel_friction.contains_key(&wheel.body_id);
                    if ui.enabled_action(has_ov, "Reset") {
                        bundle.overrides.wheel_friction.remove(&wheel.body_id);
                        edited = true;
                    }
                    ui.end_row();
                }
            });
        });
        edited
    }

    fn wheel_kind_label(kind: WheelSurfaceKind) -> &'static str {
        match kind {
            WheelSurfaceKind::Omni => "Omni",
            WheelSurfaceKind::Traction => "Traction",
        }
    }
}
use super::compact_cad_label;
use crate::Form;

pub(super) fn shaft_ui(ui: &mut Form, bundle: &mut RobotCadBundle, id: &str) -> bool {
    let motor = bundle.constraints.motors.iter().find(|m| m.id == id);
    let sensor = bundle
        .constraints
        .sensors
        .iter()
        .find(|s| s.id == id && s.kind == ozton_robot_model::CadSensorKind::Rotation);
    let overrides = &mut bundle.overrides;
    let (automatic, assigned) = if let Some(m) = motor {
        (
            &m.auto_revolute_joint_id,
            overrides
                .motor_assignments
                .get(id)
                .and_then(|o| o.joint_id.as_ref()),
        )
    } else if let Some(s) = sensor {
        (
            &s.auto_revolute_joint_id,
            overrides
                .sensor_overrides
                .get(id)
                .and_then(|o| o.joint_id.as_ref()),
        )
    } else {
        return false;
    };
    let assigned = assigned.cloned();
    let effective = assigned.as_ref().unwrap_or(automatic).clone();
    let mut selected = effective.clone();
    let mut reverse = overrides
        .motor_assignments
        .get(id)
        .and_then(|o| o.reversed)
        .unwrap_or_default();
    let mut changed = false;
    ui.stack(|ui| {
        ui.strong(if motor.is_some() {
            "Motor output"
        } else {
            "Sensor shaft"
        });
        let label = effective
            .as_ref()
            .and_then(|id| bundle.constraints.joints.iter().find(|j| j.id == *id))
            .map(|j| compact_cad_label(&j.name))
            .unwrap_or_else(|| "Unassigned".into());
        ui.menu(label, |ui| {
            ui.choice(&mut selected, None, "Unassigned");
            for j in &bundle.constraints.joints {
                ui.choice(
                    &mut selected,
                    Some(j.id.clone()),
                    compact_cad_label(&j.name),
                );
            }
        });
        let mut next = assigned;
        if selected != effective {
            next = Some(selected);
            changed = true;
        }
        if ui.enabled_action(next.is_some(), "Use detected shaft") {
            next = None;
            changed = true;
        }
        if motor.is_some() {
            changed |= ui.toggle(&mut reverse, "Reverse simulated motor mount");
            if changed {
                let item = overrides.motor_assignments.entry(id.into()).or_default();
                item.joint_id = next;
                item.reversed = reverse.then_some(true);
                if item.joint_id.is_none() && !reverse {
                    overrides.motor_assignments.remove(id);
                }
            }
        } else if changed {
            overrides
                .sensor_overrides
                .entry(id.into())
                .or_default()
                .joint_id = next;
        }
    });
    changed
}

impl super::SimConfigPanel {
    pub(crate) fn gear_properties(&mut self, ui: &mut Form, index: usize) {
        let Some(bundle) = self.bundle.as_mut() else {
            return;
        };
        let Some(rel) = bundle.constraints.gear_relations.get(index) else {
            return;
        };
        ui.heading("Gear relation");
        ui.label(&rel.name);
        let joint = |id: &str| {
            bundle
                .constraints
                .joints
                .iter()
                .find(|j| j.id == id)
                .map(|j| compact_cad_label(&j.name))
                .unwrap_or_else(|| id.to_owned())
        };
        ui.readout("Mate A", joint(&rel.joint_a));
        ui.readout("Mate B", joint(&rel.joint_b));
        let ratio = |r: f64, reverse: bool| {
            format!("{r:.4} · {}", if reverse { "Reversed" } else { "Forward" })
        };
        ui.readout(
            "CAD ratio B/A",
            ratio(rel.ratio_b_per_a, rel.reverse_direction),
        );
        if let Some(saved) = bundle.overrides.gear_relations.get(&rel.id) {
            ui.weak("Saved simulation override");
            ui.label(if saved.disabled {
                "Disabled".to_owned()
            } else {
                ratio(
                    saved.ratio_b_per_a.unwrap_or(rel.ratio_b_per_a),
                    saved.reverse_direction.unwrap_or(rel.reverse_direction),
                )
            });
            if ui.button("Restore CAD relation") {
                bundle.overrides.gear_relations.remove(&rel.id);
                self.dirty = true;
                self.revision += 1;
                let snapshot = bundle.clone();
                self.recompile(&snapshot);
            }
        }
        ui.weak("Restart running simulations after saving gear changes.");
    }
}
