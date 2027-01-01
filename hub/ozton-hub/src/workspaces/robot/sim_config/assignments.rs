//! Manual overrides for motor -> revolute mate assignments, explicit gear relations,
//! and wheel / omniwheel roller friction surfaces.

use ozton_robot_model::RobotCadBundle;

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
