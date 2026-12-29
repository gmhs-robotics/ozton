use super::{field_control::session, ipc, Form, SdCard, Sim, SimMode, SimSpeed, SimulationCommand};

impl Sim {
    pub(super) fn settings(&mut self, ui: &mut Form, id: u64) {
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
        ui.separator();
        ui.heading("Session");
        ui.strong("SD card");
        ui.weak(match &self.sd_card {
            SdCard::Project => "Project folder · sd/".to_string(),
            SdCard::Ejected => "Ejected".to_string(),
            SdCard::Folder(path) => path.display().to_string(),
        });
        if !self.locked() {
            ui.row(|ui| {
                if !matches!(self.sd_card, SdCard::Project) {
                    ui.command_button(
                        true,
                        false,
                        "Project SD",
                        session(id, SimulationCommand::ProjectSd),
                    );
                }
                ui.command_button(
                    true,
                    false,
                    "Choose folder…",
                    session(id, SimulationCommand::MountSd),
                );
                if !matches!(self.sd_card, SdCard::Ejected) {
                    ui.command_button(
                        true,
                        false,
                        "Eject",
                        session(id, SimulationCommand::EjectSd),
                    );
                }
            });
        }
        let prev_speed = self.speed;
        let speed_editable = !self.locked() || self.running();
        ui.enabled(speed_editable, |ui| {
            ui.select(
                "Run speed",
                &mut self.speed,
                SimSpeed::ALL.map(|s| (s, s.label().to_owned())),
            );
        });
        if speed_editable && self.speed != prev_speed {
            if let Some(bridge) = &self.bridge {
                bridge.send(ipc::SimCommand::SetSpeed(self.speed.to_protocol()));
            }
        }
    }
}
