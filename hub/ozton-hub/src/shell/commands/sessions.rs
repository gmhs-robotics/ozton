use super::Hub;
use crate::{
    app::live::UsbCaptureCommand,
    sim::SimulationCommand,
    workspaces::field::{competition::Action, Source},
};

#[derive(Clone, Copy)]
pub(crate) enum SessionCommand {
    Simulation(SimulationCommand),
    Usb(UsbCaptureCommand),
    Field(Action),
}

impl Hub {
    pub(super) fn dispatch_session(&mut self, id: u64, command: SessionCommand) -> bool {
        if self
            .model
            .field
            .tab_mut(id)
            .is_some_and(|t| t.inspecting_history())
            && !matches!(
                command,
                SessionCommand::Simulation(SimulationCommand::Stop)
                    | SessionCommand::Usb(UsbCaptureCommand::Stop)
                    | SessionCommand::Field(Action::Set(ozton_log::CompetitionMode::Disabled))
            )
        {
            return false;
        }
        let root = self.model.root().map(ToOwned::to_owned);
        if matches!(
            command,
            SessionCommand::Simulation(
                SimulationCommand::Start
                    | SimulationCommand::StartDriver
                    | SimulationCommand::DriveDemo
                    | SimulationCommand::RunBehaviorBatch
            )
        ) {
            if let Some(root) = &root {
                let editor = &mut self.model.behaviors;
                editor.load_once(root);
                if !editor.loaded() {
                    let message = format!("Could not load behavior profiles: {}", editor.notice);
                    self.model.fail(message);
                    return true;
                }
            }
        }
        let blocked = self.model.deployment.busy() || self.model.terminal.busy();
        let sim_blocked = blocked || self.model.sim_building();
        let occupied = if matches!(command, SessionCommand::Usb(UsbCaptureCommand::Connect)) {
            self.model.field.occupied_ports(id)
        } else {
            Vec::new()
        };
        if id == 0 {
            return match (self.model.field.draft.as_mut(), command) {
                (Some(Source::Usb(live)), SessionCommand::Usb(command)) => {
                    match live.dispatch_capture(command, root.as_deref(), blocked, &occupied) {
                        Ok(changed) => changed,
                        Err(error) => {
                            self.model.fail(error);
                            true
                        }
                    }
                }
                (Some(Source::Simulation(sim)), SessionCommand::Simulation(command))
                    if !matches!(
                        command,
                        SimulationCommand::Start
                            | SimulationCommand::DriveDemo
                            | SimulationCommand::StartDriver
                            | SimulationCommand::RunBehaviorBatch
                    ) =>
                {
                    sim.dispatch_simulation(command, root.as_deref(), sim_blocked)
                }
                _ => false,
            };
        }
        let Some(tab) = self.model.field.tab_mut(id) else {
            return false;
        };
        if matches!(command, SessionCommand::Field(_)) && !tab.source.has_field_control() {
            return false;
        }
        match (&mut tab.source, command) {
            (
                Source::Simulation(sim),
                SessionCommand::Simulation(SimulationCommand::RunBehaviorBatch),
            ) => root
                .as_deref()
                .is_some_and(|root| sim.run_behavior_batch(root, &self.model.behaviors)),
            (Source::Simulation(sim), SessionCommand::Simulation(command)) => {
                sim.dispatch_simulation(command, root.as_deref(), sim_blocked)
            }
            (Source::Usb(live), SessionCommand::Field(action)) => live.set_field(action),
            (Source::Simulation(sim), SessionCommand::Field(action)) if sim.running() => {
                sim.set_field(action)
            }
            (Source::Usb(live), SessionCommand::Usb(command)) => {
                match live.dispatch_capture(command, root.as_deref(), blocked, &occupied) {
                    Ok(changed) => changed,
                    Err(error) => {
                        self.model.fail(error);
                        true
                    }
                }
            }
            _ => false,
        }
    }
}
