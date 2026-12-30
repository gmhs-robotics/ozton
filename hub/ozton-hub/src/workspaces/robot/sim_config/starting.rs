use ozton_robot_model::{components::ComponentProfiles, JointKind};
use ozton_simulator::PhysicsWorld;

use super::{mpsc, Form, SimConfigPanel};
mod controls;
mod drag;
mod motion;
mod preview;
#[cfg(test)]
mod tests;

#[derive(Default)]
pub(super) struct Editor {
    selection: Option<String>,
    query: String,
    picking: bool,
    target_entry: Option<String>,
    physics: bool,
    speed: Option<f64>,
    motion: Option<motion::Motion>,
    tie_requested: bool,
    pending: Option<(u64, mpsc::Receiver<Result<ComponentProfiles, String>>)>,
    message: Option<String>,
    duration: Option<u32>,
    drag: Option<drag::Drag>,
}

impl SimConfigPanel {
    pub(crate) fn motion_frame(&self) -> Option<&motion::Frame> {
        self.pose.motion.as_ref()?.frame.as_ref()
    }
    pub(crate) fn previewing_joint(&self) -> bool {
        self.pose.motion.is_some()
    }
    pub(crate) fn moving_joint(&self) -> bool {
        self.pose
            .motion
            .as_ref()
            .is_some_and(motion::Motion::moving)
    }
    pub(crate) fn discard_motion(&mut self) {
        if self.pose.motion.take().is_some() {
            self.pose.target_entry = None;
            self.pose.drag = None;
            self.pose.message = None;
        }
    }
    pub(crate) fn take_tie_request(&mut self) -> bool {
        std::mem::take(&mut self.pose.tie_requested)
    }
    pub(super) fn poll_motion(&mut self) {
        let Some(motion) = &mut self.pose.motion else {
            return;
        };
        let result = if motion.revision != self.revision {
            Err("Robot changed. Preview discarded.".into())
        } else {
            motion.poll(self.pose.speed.unwrap_or(1.))
        };
        if let Err(error) = result {
            self.discard_motion();
            self.pose.message = Some(error);
        }
    }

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
        match self.compiler.compile(&next) {
            Ok(spec) => {
                self.spec = Some(spec);
                self.bundle = Some(next);
                self.dirty = true;
                self.inspection = None;
                self.revision += 1;
                self.geometry_revision = self.revision;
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
        if self.bundle.is_none() {
            ui.weak("Import the robot under Physics first.");
            return;
        };
        if let Some(text) = &self.pose.message {
            ui.weak(text);
        }
        if self.pose.pending.is_some() {
            ui.weak("Simulating gravity…");
            return;
        }
        if self.spec.is_none() {
            ui.weak("Resolve the model errors under Physics.");
            return;
        }
        self.joint_controls(ui);
        if self.pose.motion.is_some() {
            return;
        }
        ui.separator();
        let Some(spec) = self.spec.as_ref() else {
            return;
        };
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
        if ui.button("Reset all to CAD") {
            self.update_pose(ComponentProfiles::default(), false);
        }
    }
}
