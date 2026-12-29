use ozton_simulator::{competition::MatchTiming, MatchMode, SimFidelity};

use super::{
    field_control::{session, SimulationCommand},
    ipc::SimCommand,
    Sim, SimMode,
};
use crate::Form;

#[derive(Default)]
pub(super) struct Practice {
    pub alliance: Option<&'static str>,
    pub starts: std::collections::BTreeMap<String, [f64; 3]>,
    pub format: MatchMode,
    pub timing: MatchTiming,
    pub active: Option<MatchTiming>,
    pub custom: bool,
    pub pose: [f64; 3],
    pub project_fidelity: SimFidelity,
    pub fidelity: Option<SimFidelity>,
    pub preset: super::quality::Preset,
}

impl Sim {
    pub(super) fn launch_start(&self) -> ozton_simulator::launch::Start {
        ozton_simulator::launch::Start {
            pose: self.practice.custom.then(|| self.start_pose()),
            alliance: self.practice.alliance,
        }
    }

    pub fn start_pose(&self) -> [f64; 3] {
        if self.practice.custom {
            let [x, y, h] = self.practice.pose;
            [x, y, h.to_radians()]
        } else {
            self.practice
                .starts
                .get(&self.route)
                .copied()
                .unwrap_or_default()
        }
    }

    /// Update the starting pose before the run locks. Returns false if locked or non-finite.
    pub fn set_start_pose(&mut self, x_m: f64, y_m: f64, heading_rad: f64) -> bool {
        if self.locked() || !x_m.is_finite() || !y_m.is_finite() || !heading_rad.is_finite() {
            return false;
        }
        let limit = f64::from(crate::scene::placement::FIELD_HALF_M);
        let x = x_m.clamp(-limit, limit);
        let y = y_m.clamp(-limit, limit);
        let mut h = heading_rad.rem_euclid(std::f64::consts::TAU);
        if h > std::f64::consts::PI {
            h -= std::f64::consts::TAU;
        }
        self.practice.custom = true;
        self.practice.pose = [x, y, h.to_degrees()];
        true
    }

    pub(super) fn manual_switch(&mut self, ui: &mut Form, id: u64) {
        let mode = self.status().map_or(self.mode, |s| {
            if s.comp_status & 1 != 0 {
                SimMode::Disabled
            } else if s.comp_status & 2 != 0 {
                SimMode::Autonomous
            } else {
                SimMode::Driver
            }
        });
        ui.segmented(|ui| {
            for (label, value) in [
                ("Driver", SimMode::Driver),
                ("Auton", SimMode::Autonomous),
                ("Disabled", SimMode::Disabled),
            ] {
                ui.segment_command(
                    label,
                    value == mode,
                    session(id, SimulationCommand::SetMode(value)),
                );
            }
        });
    }

    pub(super) fn reset_controls(&self, ui: &mut Form, id: u64) {
        if self.bridge.is_some() {
            ui.row(|ui| {
                ui.command_button(
                    true,
                    false,
                    "Reset robot",
                    session(id, SimulationCommand::ResetRobot),
                );
                ui.command_button(
                    true,
                    false,
                    "Reset field",
                    session(id, SimulationCommand::ResetField),
                );
            });
        }
    }

    pub(super) fn can_edit_physics(&self) -> bool {
        !self.locked() || (self.running() && self.mode != SimMode::Match)
    }

    pub(super) fn fidelity(&self) -> SimFidelity {
        self.practice.fidelity.unwrap_or_else(|| {
            let settings = self.practice.project_fidelity;
            if matches!(self.mode, SimMode::Driver | SimMode::Disabled)
                || (self.mode == SimMode::Match && self.practice.timing.driver_s > 0)
            {
                settings.for_driver()
            } else {
                settings
            }
        })
    }

    pub(super) fn apply_fidelity(&mut self, next: Option<SimFidelity>) {
        if !self.can_edit_physics() || self.practice.fidelity == next {
            return;
        }
        self.practice.fidelity = next;
        if let Some(bridge) = &self.bridge {
            bridge.send(SimCommand::Fidelity(self.fidelity()));
        }
    }
}
