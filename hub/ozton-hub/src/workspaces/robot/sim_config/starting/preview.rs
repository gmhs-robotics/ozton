use std::f64::consts::TAU;

use super::{Form, SimConfigPanel};

impl SimConfigPanel {
    pub(super) fn preview_actions(&mut self, ui: &mut Form) {
        let Some(motion) = &mut self.pose.motion else {
            return;
        };
        let mut keep = false;
        let mut tie = false;
        let mut discard = false;
        ui.panel(|ui| {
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

    pub(super) fn keep_motion(&mut self, tie: bool) {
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
