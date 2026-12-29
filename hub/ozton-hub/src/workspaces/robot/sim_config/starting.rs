use ozton_robot_model::{components::ComponentProfiles, JointKind};
use ozton_simulator::PhysicsWorld;

use super::{mpsc, Form, SimConfigPanel};
mod drag;
use crate::ui::form::units::{AngleUnit, LengthUnit};

#[derive(Default)]
pub(super) struct Editor {
    selection: Option<String>,
    pending: Option<(u64, mpsc::Receiver<Result<ComponentProfiles, String>>)>,
    message: Option<String>,
    duration: Option<u32>,
    drag: Option<drag::Drag>,
}

impl SimConfigPanel {
    pub(crate) fn selected_joint(&self) -> Option<&str> {
        self.pose.selection.as_deref()
    }
    fn update_pose(&mut self, components: ComponentProfiles, settled: bool) {
        let Some(bundle) = &self.bundle else { return };
        let mut next = bundle.clone();
        let p = &mut next.overrides.components;
        p.start_joints_rad = components.start_joints_rad;
        p.start_slides_m = components.start_slides_m;
        p.start_free_bodies = components.start_free_bodies;
        if !settled {
            let Some(spec) = &self.spec else { return };
            if let Err(e) = spec.follow_strings(p) {
                self.pose.message = Some(e.to_string());
                return;
            }
        } else {
            p.cables = components.cables;
        }
        match next.compile() {
            Ok(spec) => {
                self.spec = Some(spec);
                self.bundle = Some(next);
                self.dirty = true;
                self.inspection = None;
                self.revision += 1;
                self.compile_error = None;
                self.pose.message = None;
            }
            Err(err) => self.pose.message = Some(err.to_string()),
        }
    }
    pub(super) fn poll_settle(&mut self) {
        let Some((revision, rx)) = &self.pose.pending else {
            return;
        };
        let result = rx.try_recv();
        if matches!(result, Err(mpsc::TryRecvError::Empty)) {
            return;
        }
        let stale = *revision != self.revision;
        self.pose.pending = None;
        if stale {
            self.pose.message = Some("Robot changed. Run the preview again.".into());
            return;
        }
        match result {
            Ok(Ok(profiles)) => {
                self.update_pose(profiles, true);
                if self.pose.message.is_none() {
                    self.pose.message =
                        Some("Gravity preview applied to the draft. Save to use this pose.".into());
                }
            }
            Ok(Err(e)) => self.pose.message = Some(e),
            Err(_) => self.pose.message = Some("Gravity preview stopped.".into()),
        }
    }
    pub(crate) fn pose_ui(&mut self, ui: &mut Form) {
        let Some(bundle) = self.bundle.as_ref() else {
            ui.weak("Import the robot under Physics first.");
            return;
        };
        if let Some(text) = &self.pose.message {
            ui.weak(text);
        }
        let profiles = &bundle.overrides.components;
        if ui.button("Reset all to CAD") {
            self.update_pose(ComponentProfiles::default(), false);
            return;
        }
        let Some(spec) = self.spec.as_ref() else {
            ui.weak("Resolve the model errors under Physics.");
            return;
        };
        if self.pose.pending.is_some() {
            ui.weak("Simulating gravity…");
            return;
        }
        ui.weak("Drag a moving part left or right, or choose a joint. Values are relative to CAD.");
        let options: Vec<_> = spec
            .joints
            .iter()
            .map(|j| (j.id.clone(), super::compact_cad_label(&j.name)))
            .chain(profiles.slides.keys().map(|id| (id.clone(), id.clone())))
            .collect();
        let label = options
            .iter()
            .find(|(id, _)| Some(id) == self.pose.selection.as_ref())
            .map_or("Choose joint", |(_, name)| name.as_str());
        ui.menu(label, |ui| {
            for (index, (id, name)) in options.iter().enumerate() {
                if ui.button(format!("{} · {name}", index + 1)) {
                    self.pose.selection = Some(id.clone());
                }
            }
        });
        let mut edit = None;
        if let Some(id) = &self.pose.selection {
            if let Some(j) = spec.joints.iter().find(|j| j.id == *id) {
                let JointKind::Revolute { limits_rad, .. } = j.kind;
                let mut value = profiles
                    .start_joints_rad
                    .get(id)
                    .copied()
                    .unwrap_or_default();
                let mut changed = ui.quantity_unit(
                    "Rotation",
                    &mut value,
                    AngleUnit::Deg,
                    limits_rad.map(|[a, b]| a..=b),
                );
                ui.row(|ui| {
                    for (name, step) in [("−5°", -5_f64), ("Zero", 0.), ("+5°", 5.)] {
                        if ui.button(name) {
                            value = if step == 0. {
                                0.
                            } else {
                                value + step.to_radians()
                            };
                            changed = true;
                        }
                    }
                });
                if changed {
                    edit = Some(value);
                }
            } else if let Ok([a, b]) = spec.slide_limits(id) {
                let mut value = profiles.start_slides_m.get(id).copied().unwrap_or_default();
                if ui.quantity_unit("Travel", &mut value, LengthUnit::In, Some(a..=b)) {
                    edit = Some(value);
                }
            }
        }
        if let Some(value) = edit {
            self.edit_selected_joint(value);
            return;
        }
        ui.panel(|ui| {
            ui.strong("Gravity preview");
            ui.weak(
                "Chassis fixed · motors off. Captures joint angles, guide travel and free parts.",
            );
            let duration = self.pose.duration.get_or_insert(500);
            ui.number(duration, Some(1..=5000), " ms");
            if ui.primary("Settle mechanisms") {
                let ticks = *duration;
                let robot = spec.clone();
                let (tx, rx) = mpsc::channel();
                self.pose.pending = Some((self.revision, rx));
                self.pose.message = None;
                std::thread::spawn(move || {
                    let _ = tx
                        .send(PhysicsWorld::settle_start(robot, ticks).map_err(|e| e.to_string()));
                });
            }
        });
    }
}
