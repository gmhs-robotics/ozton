//! Manual overrides for motor -> revolute mate assignments, explicit gear relations,
//! and wheel / omniwheel roller friction surfaces.

use ozton_robot_model::{GearRelationOverride, RobotCadBundle};

pub(super) mod treads;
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
    ui.panel(|ui| {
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
            changed |= ui.toggle(&mut reverse, "Reverse motor");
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

pub(super) fn gear_relations_ui(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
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
