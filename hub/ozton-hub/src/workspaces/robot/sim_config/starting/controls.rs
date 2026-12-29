use std::f64::consts::TAU;

use super::{Form, JointKind, SimConfigPanel};
use crate::ui::form::units::{AngleUnit, LengthUnit};

impl SimConfigPanel {
    pub(super) fn joint_controls(&mut self, ui: &mut Form) {
        let Some(spec) = self.spec.as_ref() else {
            return;
        };
        let profiles = &spec.components;
        let options: Vec<_> = spec
            .joints
            .iter()
            .map(|j| (j.id.as_str(), super::super::compact_cad_label(&j.name)))
            .chain(profiles.slides.keys().map(|id| (id.as_str(), id.clone())))
            .collect();
        let label = options
            .iter()
            .find(|(id, _)| Some(*id) == self.pose.selection.as_deref())
            .map_or("Choose joint", |(_, name)| name.as_str());
        ui.weak("Drag left or right to move a joint. Zero is the CAD pose.");
        ui.enabled(self.pose.motion.is_none(), |ui| {
            if ui.button(label) {
                self.pose.picking = !self.pose.picking;
            }
        });
        if self.pose.picking {
            ui.panel(|ui| {
                ui.text(&mut self.pose.query, "Find a joint…");
                let query = self.pose.query.trim().to_lowercase();
                let mut found = false;
                for (index, (id, name)) in options.iter().enumerate() {
                    if name.to_lowercase().contains(&query) {
                        found = true;
                        if ui.button(format!("{} · {name}", index + 1)) {
                            self.pose.selection = Some(id.to_string());
                            self.pose.target_entry = None;
                            self.pose.picking = false;
                            self.pose.message = None;
                            self.pose.query.clear();
                        }
                    }
                }
                if !found {
                    ui.weak("No matching joints");
                }
            });
            return;
        }
        let Some(id) = &self.pose.selection else {
            return;
        };
        let Some(j) = spec.joints.iter().find(|j| j.id == *id) else {
            if let Ok([a, b]) = spec.slide_limits(id) {
                let mut value = profiles.start_slides_m.get(id).copied().unwrap_or_default();
                if ui.quantity_unit("Travel", &mut value, LengthUnit::In, Some(a..=b)) {
                    self.edit_selected_joint(value);
                }
            }
            return;
        };
        let JointKind::Revolute { limits_rad, .. } = j.kind;
        let start = profiles
            .start_joints_rad
            .get(id)
            .copied()
            .unwrap_or_default();
        let mut angle = self.pose.motion.as_ref().map_or(start, |m| m.target);
        ui.enabled(self.pose.motion.is_none(), |ui| {
            ui.toggle(&mut self.pose.physics, "Move with physics");
        });
        if self.pose.physics {
            ui.weak("Chassis fixed · motors off · gravity on");
            if !profiles.cables.is_empty() && profiles.slides.is_empty() {
                ui.colored_label(
                    ui.p.yellow,
                    "No linear guides. Sliding parts rely on contact.",
                );
            }
            let speed = self.pose.speed.get_or_insert(1.);
            ui.row(|ui| {
                ui.label("Speed");
                for v in [0.5, 1., 2.] {
                    let label = format!("{v} rev/s");
                    if *speed == v {
                        ui.primary(label);
                    } else if ui.button(label) {
                        *speed = v;
                    }
                }
            });
        }
        let mut changed = false;
        ui.scope(id, |ui| {
            if self.pose.physics {
                // Only start a typed move after the complete signed number is entered.
                let (unit, scale) = if limits_rad.is_none() {
                    ("turns", TAU)
                } else {
                    ("°", 1_f64.to_radians())
                };
                let mut text = self
                    .pose
                    .target_entry
                    .clone()
                    .unwrap_or_else(|| ((angle / scale * 10000.).round() / 10000.).to_string());
                ui.row(|ui| {
                    ui.label("Target");
                    if ui.text(&mut text, "0") {
                        self.pose.target_entry = Some(text.clone());
                    }
                    ui.label(unit);
                    let requested = text
                        .trim()
                        .parse::<f64>()
                        .ok()
                        .map(|v| v * scale)
                        .filter(|v| v.is_finite());
                    if ui.enabled_action(requested.is_some(), "Move") {
                        if let Some(v) = requested {
                            angle = v;
                            changed = true;
                        }
                    }
                });
            } else {
                changed = ui.quantity_unit(
                    "Rotation",
                    &mut angle,
                    AngleUnit::Deg,
                    limits_rad.map(|[a, b]| a..=b),
                );
            }
            ui.row(|ui| {
                for (name, step) in [
                    ("−1 turn", -360_f64),
                    ("−5°", -5.),
                    ("Zero", 0.),
                    ("+5°", 5.),
                    ("+1 turn", 360.),
                ] {
                    if step.abs() == 360. && (!self.pose.physics || limits_rad.is_some()) {
                        continue;
                    }
                    if ui.button(name) {
                        angle = if step == 0. {
                            0.
                        } else {
                            let from = self
                                .pose
                                .motion
                                .as_ref()
                                .filter(|m| m.paused && !m.at_target())
                                .and_then(|m| m.frame.as_ref())
                                .map_or(angle, |f| f.angle);
                            from + step.to_radians()
                        };
                        changed = true;
                    }
                }
            });
        });
        if changed {
            self.edit_selected_joint(angle);
        }
        if self.pose.motion.is_some() {
            if changed {
                ui.window.request_animation_frame();
            }
            self.preview_actions(ui);
        } else if self.pose.physics {
            ui.weak("Set a target to preview motion. Pause to keep the pose or tie a string.");
        }
    }
}
