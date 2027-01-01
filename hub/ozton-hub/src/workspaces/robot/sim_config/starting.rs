use std::f64::consts::TAU;

use ozton_robot_model::{components::ComponentProfiles, JointKind};
use ozton_simulator::PhysicsWorld;

use super::{mpsc, Form, SimConfigPanel};
mod controls;
mod drag;
mod motion;

impl SimConfigPanel {
    fn preview_actions(&mut self, ui: &mut Form) {
        let Some(motion) = &mut self.pose.motion else {
            return;
        };
        let mut keep = false;
        let mut tie = false;
        let mut discard = false;
        ui.stack(|ui| {
            let arrived = motion.at_target();
            ui.row(|ui| {
                if arrived {
                    ui.colored_label(ui.p.green, "At target");
                } else if motion.paused {
                    ui.strong("Paused");
                    if ui.button("Resume") {
                        motion.resume();
                        ui.window.request_animation_frame();
                    }
                } else {
                    ui.strong("Moving");
                    if ui.button("Pause") {
                        motion.paused = true;
                    }
                }
            });
            if let Some(frame) = &motion.frame {
                let angle = if frame.angle.abs() < 0.00005 * TAU {
                    0.
                } else {
                    frame.angle
                };
                ui.monospace(format!(
                    "{:+.4} turns  ·  {:.1}°",
                    angle / TAU,
                    angle.to_degrees()
                ));
                if let Err(message) = &frame.pose {
                    ui.colored_label(ui.p.yellow, message);
                }
                if !frame.cables.is_empty() {
                    ui.section(format!("Strings · {}", frame.cables.len()), false, |ui| {
                        for (id, cable) in &frame.cables {
                            let state = if cable.broken {
                                "Broken".to_string()
                            } else if cable.unresolved {
                                "Unresolved".to_string()
                            } else if cable.slack_m > 0. {
                                format!("{:.1} mm slack", cable.slack_m * 1000.)
                            } else {
                                format!("{:.1} N", cable.tension_n)
                            };
                            let mut line = format!("{id} · {state}");
                            if let Some(c) = frame.pose.as_ref().ok().and_then(|p| p.cables.get(id))
                            {
                                for tie in [c.start_tie, c.end_tie].into_iter().flatten() {
                                    let wraps = tie.wrap_rad / TAU;
                                    if wraps > 0. {
                                        line.push_str(&format!(" · {wraps:.2} wraps"));
                                    }
                                }
                            }
                            ui.label(line);
                        }
                    });
                }
                let ready = !motion.moving() && frame.pose.is_ok();
                ui.enabled(ready, |ui| {
                    ui.row(|ui| {
                        keep = ui.button("Keep pose");
                        tie = ui.primary("Keep & tie string");
                    })
                });
            } else {
                ui.weak("Preparing mechanics…");
            }
            discard = ui.button("Discard");
        });
        if discard {
            self.discard_motion();
        } else if keep || tie {
            self.keep_motion(tie);
        } else if motion.moving() {
            self.poll_motion();
        }
    }

    fn keep_motion(&mut self, tie: bool) {
        let Some(motion) = self.pose.motion.as_mut() else {
            return;
        };
        if motion.moving()
            || motion.revision != self.revision
            || !motion.frame.as_ref().is_some_and(|f| f.pose.is_ok())
        {
            return;
        }
        let Some(Ok(pose)) = motion.frame.take().map(|f| f.pose) else {
            return;
        };
        self.discard_motion();
        self.update_pose(pose, true);
        if self.pose.message.is_none() {
            self.pose.tie_requested = tie;
            self.pose.message = Some("Pose kept in the draft. Save to use it.".into());
        }
    }
}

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
        ui.stack(|ui| {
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

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use ozton_robot_model::RobotCadBundle;

    use super::SimConfigPanel;

    fn panel() -> SimConfigPanel {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton");
        let bundle = RobotCadBundle::load_file(&path, None).unwrap();
        let spec = bundle.compile().unwrap();
        let mut panel = SimConfigPanel::default();
        panel.pose.selection = Some(spec.joints[0].id.clone());
        panel.pose.physics = true;
        panel.bundle = Some(bundle);
        panel.spec = Some(spec);
        panel
    }

    fn wait_for_pause(panel: &mut SimConfigPanel) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while panel.moving_joint() {
            assert!(Instant::now() < deadline, "preview did not pause");
            panel.poll_motion();
            std::thread::yield_now();
        }
        assert!(panel.pose.message.is_none(), "{:?}", panel.pose.message);
    }

    #[test]
    fn preview_only_writes_the_draft_on_keep() {
        let mut panel = panel();
        let id = panel.selected_joint().unwrap().to_owned();
        let original = panel
            .bundle()
            .unwrap()
            .overrides
            .components
            .start_joints_rad
            .clone();
        panel.edit_selected_joint(0.1);
        wait_for_pause(&mut panel);
        panel.discard_motion();
        assert_eq!(
            panel
                .bundle()
                .unwrap()
                .overrides
                .components
                .start_joints_rad,
            original
        );
        assert!(!panel.has_changes());

        panel.edit_selected_joint(-0.3);
        panel.poll_motion();
        panel.pose.motion.as_mut().unwrap().paused = true;
        wait_for_pause(&mut panel);
        panel.edit_selected_joint(0.2);
        wait_for_pause(&mut panel);
        panel.keep_motion(true);
        assert!(panel.has_changes());
        assert!(panel.take_tie_request());
        assert!(!panel.take_tie_request());
        assert!(!panel.previewing_joint());
        assert!(
            (panel
                .bundle()
                .unwrap()
                .overrides
                .components
                .start_joints_rad[&id]
                - 0.2)
                .abs()
                < 0.001
        );
    }

    #[test]
    fn stale_preview_cannot_replace_a_newer_draft() {
        let mut panel = panel();
        panel.edit_selected_joint(0.1);
        panel.revision += 1;
        panel.poll_motion();
        assert!(!panel.previewing_joint());
        assert!(panel.pose.message.is_some());
        assert!(!panel.has_changes());
    }
}
