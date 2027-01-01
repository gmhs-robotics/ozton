//! Driver-facing field control. Timed runs belong to the simulated field switch.
use ozton_simulator::competition::MatchStage;

use super::{behaviors, ipc, Form, Path, SdCard, Sim, SimMode};
use crate::{
    shell::commands::{Command, SessionCommand},
    ui::Button,
};

#[derive(Clone, Copy)]
pub(crate) enum SimulationCommand {
    Discover,
    Start,
    StartDriver,
    DriveDemo,
    RunBehaviorBatch,
    CancelBuild,
    Stop,
    SwitchToPractice,
    MountSd,
    EjectSd,
    ProjectSd,
    SetMode(SimMode),
    ResetRobot,
    ResetField,
    Recharge,
    Cool,
    SetQuality(ozton_simulator::spec::PhysicsQuality),
}

pub(super) fn session(id: u64, command: SimulationCommand) -> Command {
    Command::Session(id, SessionCommand::Simulation(command))
}

impl Sim {
    pub(crate) fn set_field(
        &mut self,
        action: crate::workspaces::field::competition::Action,
    ) -> bool {
        use ozton_log::CompetitionMode;

        use crate::workspaces::field::competition::Action;
        match action {
            Action::Run(timing) => {
                if timing.autonomous_s > 0 && !self.can_enable_autonomous() {
                    return false;
                }
                let Some(bridge) = &self.bridge else {
                    return false;
                };
                self.practice.active = Some(timing);
                self.mode = SimMode::Match;
                bridge.send(ipc::SimCommand::RunMatch(timing));
            }
            Action::Set(mode) => {
                if mode == CompetitionMode::Autonomous && !self.can_enable_autonomous() {
                    return false;
                }
                self.set_mode(match mode {
                    CompetitionMode::Disabled => SimMode::Disabled,
                    CompetitionMode::Autonomous => SimMode::Autonomous,
                    CompetitionMode::DriverControl => SimMode::Driver,
                });
            }
        }
        true
    }

    fn can_enable_autonomous(&mut self) -> bool {
        if self.bridge.is_some() && !self.launched_with_route {
            self.last_error = Some(
                "Stop the simulation and select an autonomous routine before starting again."
                    .into(),
            );
            return false;
        }
        true
    }

    fn set_mode(&mut self, mode: SimMode) {
        use ozton_simulator::competition;
        let flags = match mode {
            SimMode::Driver => competition::DRIVER,
            SimMode::Autonomous => competition::AUTONOMOUS,
            SimMode::Disabled => self.disabled_flags(),
            SimMode::Match => return,
        };
        self.practice.active = None;
        self.mode = mode;
        if let Some(bridge) = &self.bridge {
            bridge.send(ipc::SimCommand::SetCompetition(flags));
        }
    }

    pub(crate) fn configure_source(&mut self, ui: &mut Form, root: Option<&Path>, blocked: bool) {
        self.refresh_routes(root);
        self.setup(ui, 0, true);
        self.routine_controls(ui, 0, !blocked && !self.locked());
        self.simulation_settings(ui, 0, root);
    }

    pub fn toolbar(
        &mut self,
        ui: &mut Form,
        id: u64,
        root: Option<&Path>,
        build_blocked: bool,
        replay: &mut crate::replay::Replay,
    ) {
        self.refresh_routes(root);
        let gizmos = replay.gizmos();
        if let Some(err) = &self.last_error {
            ui.colored_label(ui.p.red, err);
        }
        if self.building() || self.finishing() {
            crate::theme::inspector_row(
                ui,
                "Field",
                super::field_display_name(self.effective_field_id()),
                true,
            );
            crate::theme::inspector_row(ui, "Route", &super::route_display_name(&self.route), true);
            return;
        }
        if self.running() {
            if self.model_restart_pending {
                ui.colored_label(
                    ui.p.yellow,
                    "Restart this simulation to load the saved robot model.",
                );
            }
            self.run_controls(ui, id);
            if let Some(features) = &self.host_features {
                ui.collapsing("Simulation build", |ui| {
                    ui.weak("Cargo defaults enabled · resolved features");
                    ui.label("Project");
                    ui.weak(if features.project.is_empty() {
                        "None".into()
                    } else {
                        features.project.join(", ")
                    });
                    if let Some(sdk) = &features.ozton {
                        ui.label("Ozton");
                        ui.weak(if sdk.is_empty() {
                            "None".into()
                        } else {
                            sdk.join(", ")
                        });
                    }
                });
            }
        } else {
            self.setup(ui, id, gizmos.placement);
            self.routine_controls(ui, id, !build_blocked && root.is_some());
            ui.collapsing("Simulation build",|ui|{
                ui.weak("Host builds keep Cargo defaults. Projects requiring Ozton also request all SDK logs and the project logging feature when available. Firmware settings apply to V5 builds only.");
            });
            if self.mode == SimMode::Driver
                || (self.mode == SimMode::Match && self.practice.timing.driver_s != 0)
            {
                ui.weak("Gamepad or on-screen controls");
            }
            let timed = self.mode == SimMode::Match;
            let t = self.practice.timing;
            let valid = !timed || t.driver_s > 0 || t.autonomous_s > 0;
            if !valid {
                ui.colored_label(ui.p.red, "Set a driver or autonomous duration.");
            }
            let label = if !timed {
                "Start practice"
            } else if self.practice.format == ozton_simulator::MatchMode::HeadToHead {
                "Start match"
            } else {
                "Start skills"
            };
            if let Some(root) = root {
                if super::demo::available(root) {
                    ui.command_button_kind(
                        !build_blocked,
                        Button::Primary,
                        "Drive bundled demo",
                        session(id, SimulationCommand::DriveDemo),
                    );
                }
                ui.command_button_kind(
                    valid && !build_blocked && self.routine_ready(),
                    Button::Primary,
                    label,
                    session(id, SimulationCommand::Start),
                );
            } else {
                ui.weak("Open a robot project to start.");
            }
        }
        if self.running() {
            self.field_actions(ui, gizmos.controls);
            if self.is_driver_active() {
                self.controller_widget(ui, ui.p);
            }
        }
    }

    pub(crate) fn simulation_settings(&mut self, ui: &mut Form, id: u64, root: Option<&Path>) {
        self.refresh_routes(root);
        self.quality_settings(ui);
        self.settings(ui, id);
    }

    pub(crate) fn behavior_profiles(
        &mut self,
        ui: &mut Form,
        id: u64,
        root: Option<&Path>,
        editor: &mut behaviors::Editor,
    ) {
        self.refresh_routes(root);
        if let Some(root) = root {
            let capture = self.trace_base();
            editor.load_once(root);
            let editable = self.can_edit_physics()
                && (!self.running() || self.status().is_some_and(|s| s.behavior_draft_ready));
            self.behaviors
                .panel(ui, editor, &self.route, capture.as_deref(), editable);
            self.test_panel(ui, id, editor);
        } else {
            ui.weak("Open a robot project to assign behavior profiles.");
        }
    }

    pub(crate) fn dispatch_simulation(
        &mut self,
        command: SimulationCommand,
        root: Option<&Path>,
        build_blocked: bool,
    ) -> bool {
        match command {
            SimulationCommand::Discover if !self.locked() && !build_blocked => {
                let Some(root) = root else { return false };
                self.start(root, None, true);
            }
            SimulationCommand::Start | SimulationCommand::StartDriver
                if !self.locked() && !build_blocked =>
            {
                let Some(root) = root else {
                    return false;
                };
                self.refresh_routes(Some(root));
                if matches!(command, SimulationCommand::StartDriver) {
                    self.select_event(ozton_simulator::MatchMode::Practice);
                }
                let timing = self.practice.timing;
                if self.mode == SimMode::Match && timing.driver_s == 0 && timing.autonomous_s == 0 {
                    return false;
                }
                self.start(root, None, false);
            }
            SimulationCommand::DriveDemo if !self.locked() && !build_blocked => {
                let Some(root) = root else {
                    return false;
                };
                self.refresh_routes(Some(root));
                match super::demo::binary(root) {
                    Ok(binary) => {
                        self.select_event(ozton_simulator::MatchMode::Practice);
                        self.start(root, Some(binary), false);
                    }
                    Err(error) => self.last_error = Some(error.to_string()),
                }
            }
            SimulationCommand::CancelBuild if self.building_host() => self.cancel_build(),
            SimulationCommand::Stop if self.running() => {
                self.stop();
            }
            SimulationCommand::SwitchToPractice
                if self.running() && self.mode == SimMode::Match =>
            {
                self.set_mode(SimMode::Disabled);
            }
            SimulationCommand::EjectSd if !self.locked() => self.sd_card = SdCard::Ejected,
            SimulationCommand::ProjectSd if !self.locked() => self.sd_card = SdCard::Project,
            SimulationCommand::SetMode(mode)
                if !self.locked() || (self.running() && self.mode != SimMode::Match) =>
            {
                if mode == SimMode::Autonomous && !self.can_enable_autonomous() {
                    return false;
                }
                self.set_mode(mode);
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
            SimulationCommand::SetQuality(quality) if self.can_edit_physics() => {
                self.set_quality(quality);
            }
            _ => return false,
        }
        true
    }

    pub(crate) fn mount_sd(&mut self, directory: std::path::PathBuf) {
        if !self.locked() {
            self.sd_card = SdCard::Folder(directory);
        }
    }

    fn disabled_flags(&self) -> u32 {
        use ozton_simulator::competition::{AUTONOMOUS, DISABLED};
        let selected = self.status().filter(|s| s.received).map_or_else(
            || {
                if self.mode == SimMode::Autonomous {
                    AUTONOMOUS
                } else {
                    DISABLED
                }
            },
            |s| s.competition.flags,
        );
        selected | ozton_simulator::protocol::COMP_DISABLED
    }

    fn run_controls(&mut self, ui: &mut Form, id: u64) {
        if self.mode != SimMode::Match {
            self.reset_controls(ui, id);
        }
        let done = self
            .status()
            .and_then(|s| s.competition.clock)
            .is_some_and(|clock| clock.stage == MatchStage::Complete);
        if done {
            ui.strong("Match complete");
        }

        ui.command_button(
            true,
            false,
            "Stop simulation",
            session(id, SimulationCommand::Stop),
        );
    }
}
