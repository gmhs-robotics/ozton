//! Driver-facing field control. Timed runs belong to the simulated field switch.
use ozton_sim_core::competition::MatchStage;

use super::{behaviors, ipc, Form, Path, PathBuf, Sim, SimMode, SimSpeed};

impl Sim {
    pub fn toolbar(
        &mut self,
        ui: &mut Form,
        root: Option<&Path>,
        build_blocked: bool,
        editor: &mut behaviors::Editor,
    ) -> Option<PathBuf> {
        self.refresh_routes(root);
        if let Some(err) = &self.last_error {
            ui.colored_label(ui.p.red, err);
        }
        if self.building() {
            ui.strong(if self.building_host() {
                "Preparing robot…"
            } else {
                "Running behavior tests…"
            });
            crate::desktop_feedback::progress(ui, 0., self.build_fraction());
            if self.building_host() && ui.button("Cancel") {
                self.cancel_build();
            }
            return None;
        }
        if self.finishing() {
            ui.weak("Saving recording…");
            return None;
        }
        if self.running() {
            self.run_controls(ui);
            if self.running() {
                self.field_actions(ui);
                if self.is_driver_active() {
                    self.controller_widget(ui, ui.p);
                }
            }
        } else {
            self.setup(ui);
            if self.mode == SimMode::Driver
                || (self.mode == SimMode::Match && self.practice.timing.driver_s != 0)
            {
                ui.weak("Controller or WASD + arrows");
            }
            let timed = self.mode == SimMode::Match;
            let t = self.practice.timing;
            let valid = !timed || t.driver_s > 0 || t.autonomous_s > 0;
            if !valid {
                ui.colored_label(ui.p.red, "Set a driver or autonomous duration.");
            }
            let label = if !timed {
                "Start practice"
            } else if self.practice.format == ozton_sim_core::MatchMode::HeadToHead {
                "Start match"
            } else {
                "Start skills"
            };
            if let Some(root) = root {
                if ui.enabled(valid && !build_blocked, |ui| ui.primary(label)) {
                    self.start(root);
                }
            } else {
                ui.weak("Open a robot project to start.");
            }
        }
        let mut review = None;
        ui.collapsing("Advanced", |ui| {
            self.settings(ui);
            if let Some(root) = root {
                let capture = self.capture_path().map(Path::to_owned);
                let field = self.effective_field_id().to_string();
                editor.load_once(root);
                self.behaviors
                    .panel(ui, editor, &self.route, capture.as_deref(), self.locked());
                review = self.test_panel(ui, root, &field, editor);
            }
        });
        review
    }

    fn run_controls(&mut self, ui: &mut Form) {
        if self.mode != SimMode::Match {
            self.manual_switch(ui);
            self.reset_controls(ui);
        }
        let done = self
            .status()
            .and_then(|s| self.match_clock(s.time_s))
            .is_some_and(|(stage, _)| stage == MatchStage::Complete);
        if done {
            ui.strong("Match complete");
        }

        ui.row(|ui| {
            if ui.button(if done { "Review" } else { "Stop & review" }) {
                self.stop();
            } else if ui.button("Set up again") {
                self.return_to_setup = true;
                self.stop();
            }
        });
    }

    fn settings(&mut self, ui: &mut Form) {
        if self.running() && self.mode == SimMode::Match {
            ui.collapsing("Manual control", |ui| {
                ui.weak("Taking control ends the match timer.");
                if ui.button("Switch to practice") {
                    self.practice.active = None;
                    self.mode = SimMode::Disabled;
                    if let Some(bridge) = &self.bridge {
                        bridge.send(ipc::SimCommand::SetCompetition(
                            ozton_sim_core::competition::DISABLED,
                        ));
                    }
                }
                self.reset_controls(ui);
            });
        }
        if !self.locked() {
            #[cfg(unix)]
            ui.panel(|ui| {
                ui.weak("Simulated SD card");
                ui.row(|ui| {
                    if ui.action(true, false, "Choose mounted folder…") {
                        if let Some(directory) = rfd::FileDialog::new().pick_folder() {
                            self.sd_directory = Some(directory);
                        }
                    }
                    if ui.action(self.sd_directory.is_some(), false, "Eject") {
                        self.sd_directory = None;
                    }
                });
                if let Some(path) = &self.sd_directory {
                    ui.weak(path.display().to_string());
                }
            });
        }
        let prev_speed = self.speed;
        let speed_editable = !self.locked() || self.running();
        let mut speed_idx = SimSpeed::ALL
            .iter()
            .position(|&s| s == self.speed)
            .unwrap_or(1);
        let speed_labels = SimSpeed::ALL.map(SimSpeed::label);
        ui.enabled(speed_editable, |ui| {
            if ui.step_slider("Speed", &mut speed_idx, &speed_labels) {
                self.speed = SimSpeed::ALL[speed_idx];
            }
        });
        if speed_editable && self.speed != prev_speed {
            if let Some(bridge) = &self.bridge {
                bridge.send(ipc::SimCommand::SetSpeed(self.speed.to_protocol()));
            }
        }
        ui.separator();
        ui.weak("Physics");
        let locked = self.locked();
        ui.enabled(!locked, |ui| {
            self.physics_settings(ui);
        });
    }
}
