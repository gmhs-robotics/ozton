//! Driver-facing field control. Timed runs belong to the simulated field switch.
use ozton_sim_core::competition::MatchStage;

use super::{behaviors, ipc, Form, Path, Sim, SimMode, SimSpeed};
use crate::{
    shell::commands::{Command, SessionCommand},
    ui::Button,
};

#[derive(Clone, Copy)]
pub(crate) enum SimulationCommand {
    Start,
    StartDriver,
    RunBehaviorBatch,
    CancelBuild,
    Stop { setup_again: bool },
    SwitchToPractice,
    MountSd,
    EjectSd,
    SetMode(SimMode),
    ResetRobot,
    ResetField,
    Recharge,
    Cool,
    SetFidelity(ozton_sim_core::SimFidelity),
}

pub(super) fn session(id: u64, command: SimulationCommand) -> Command {
    Command::Session(id, SessionCommand::Simulation(command))
}

impl Sim {
    pub fn toolbar(
        &mut self,
        ui: &mut Form,
        id: u64,
        root: Option<&Path>,
        build_blocked: bool,
        editor: &mut behaviors::Editor,
    ) {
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
            crate::app::feedback::progress(ui, 0., self.build_fraction());
            if self.building_host() {
                ui.command_button(
                    true,
                    false,
                    "Cancel",
                    session(id, SimulationCommand::CancelBuild),
                );
            }
            return;
        }
        if self.finishing() {
            ui.weak("Saving recording…");
            return;
        }
        if self.running() {
            self.run_controls(ui, id);
            if self.running() {
                self.field_actions(ui);
                if self.is_driver_active() {
                    self.controller_widget(ui, ui.p);
                }
            }
        } else {
            self.setup(ui, id);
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
            if root.is_some() {
                ui.command_button_kind(
                    valid && !build_blocked,
                    Button::Primary,
                    label,
                    session(id, SimulationCommand::Start),
                );
            } else {
                ui.weak("Open a robot project to start.");
            }
        }
        ui.collapsing("Advanced", |ui| {
            self.settings(ui, id);
            if let Some(root) = root {
                let capture = self.capture_path().map(Path::to_owned);
                editor.load_once(root);
                self.behaviors
                    .panel(ui, editor, &self.route, capture.as_deref(), self.locked());
                self.test_panel(ui, id, editor);
            }
        });
    }

    pub(crate) fn dispatch_simulation(
        &mut self,
        command: SimulationCommand,
        root: Option<&Path>,
        build_blocked: bool,
    ) -> bool {
        use ozton_sim_core::competition;

        match command {
            SimulationCommand::Start | SimulationCommand::StartDriver
                if !self.locked() && !build_blocked =>
            {
                let Some(root) = root else {
                    return false;
                };
                if matches!(command, SimulationCommand::StartDriver) {
                    self.select_event(ozton_sim_core::MatchMode::Practice);
                }
                let timing = self.practice.timing;
                if self.mode == SimMode::Match && timing.driver_s == 0 && timing.autonomous_s == 0 {
                    return false;
                }
                self.start(root);
            }
            SimulationCommand::CancelBuild if self.building_host() => self.cancel_build(),
            SimulationCommand::Stop { setup_again } if self.running() => {
                self.return_to_setup = setup_again;
                self.stop();
            }
            SimulationCommand::SwitchToPractice
                if self.running() && self.mode == SimMode::Match =>
            {
                self.practice.active = None;
                self.mode = SimMode::Disabled;
                if let Some(bridge) = &self.bridge {
                    bridge.send(ipc::SimCommand::SetCompetition(competition::DISABLED));
                }
            }
            SimulationCommand::MountSd if !self.locked() => {
                if let Some(directory) = rfd::FileDialog::new().pick_folder() {
                    self.sd_directory = Some(directory);
                }
            }
            SimulationCommand::EjectSd if !self.locked() => self.sd_directory = None,
            SimulationCommand::SetMode(mode)
                if !self.locked() || (self.running() && self.mode != SimMode::Match) =>
            {
                let flags = match mode {
                    SimMode::Driver => competition::DRIVER,
                    SimMode::Autonomous => competition::AUTONOMOUS,
                    SimMode::Disabled => competition::DISABLED,
                    SimMode::Match => return false,
                };
                if let Some(bridge) = &self.bridge {
                    bridge.send(ipc::SimCommand::SetCompetition(flags));
                } else {
                    self.mode = mode;
                }
            }
            SimulationCommand::ResetRobot | SimulationCommand::ResetField if self.running() => {
                if let Some(bridge) = &self.bridge {
                    bridge.send(match command {
                        SimulationCommand::ResetRobot => {
                            let [x, y, h] = self.start_pose();
                            ipc::SimCommand::ResetPose(x, y, h)
                        }
                        _ => ipc::SimCommand::ResetWorld,
                    });
                }
            }
            SimulationCommand::Recharge | SimulationCommand::Cool if self.running() => {
                if let Some(bridge) = &self.bridge {
                    bridge.send(if matches!(command, SimulationCommand::Recharge) {
                        ipc::SimCommand::Recharge
                    } else {
                        ipc::SimCommand::Cool
                    });
                }
            }
            SimulationCommand::SetFidelity(fidelity) if !self.locked() => {
                self.practice.fidelity = fidelity;
                if let Some(bridge) = &self.bridge {
                    bridge.send(ipc::SimCommand::Fidelity(fidelity));
                }
            }
            _ => return false,
        }
        true
    }

    fn run_controls(&mut self, ui: &mut Form, id: u64) {
        if self.mode != SimMode::Match {
            self.manual_switch(ui, id);
            self.reset_controls(ui, id);
        }
        let done = self
            .status()
            .and_then(|s| self.match_clock(s.time_s))
            .is_some_and(|(stage, _)| stage == MatchStage::Complete);
        if done {
            ui.strong("Match complete");
        }

        ui.row(|ui| {
            ui.command_button(
                true,
                false,
                if done { "Review" } else { "Stop & review" },
                session(id, SimulationCommand::Stop { setup_again: false }),
            );
            ui.command_button(
                true,
                false,
                "Set up again",
                session(id, SimulationCommand::Stop { setup_again: true }),
            );
        });
    }

    fn settings(&mut self, ui: &mut Form, id: u64) {
        if self.running() && self.mode == SimMode::Match {
            ui.collapsing("Manual control", |ui| {
                ui.weak("Taking control ends the match timer.");
                ui.command_button(
                    true,
                    false,
                    "Switch to practice",
                    session(id, SimulationCommand::SwitchToPractice),
                );
                self.reset_controls(ui, id);
            });
        }
        if !self.locked() {
            ui.panel(|ui| {
                ui.weak("Simulated SD card");
                ui.row(|ui| {
                    ui.command_button(
                        true,
                        false,
                        "Choose mounted folder…",
                        session(id, SimulationCommand::MountSd),
                    );
                    ui.command_button(
                        self.sd_directory.is_some(),
                        false,
                        "Eject",
                        session(id, SimulationCommand::EjectSd),
                    );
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
            self.physics_settings(ui, id);
        });
    }
}
