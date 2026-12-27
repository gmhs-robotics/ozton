use ozton_sim_core::{competition::MatchTiming, MatchMode, SimFidelity};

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
    pub fidelity: SimFidelity,
}

impl Sim {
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

    pub(super) fn physics_settings(&mut self, ui: &mut Form, id: u64) {
        let f = &mut self.practice.fidelity;
        let old = *f;
        ui.row(|ui| {
            ui.command_button(
                true,
                false,
                "Realistic",
                session(id, SimulationCommand::SetFidelity(SimFidelity::realistic())),
            );
            ui.command_button(
                true,
                false,
                "Fast auton",
                session(
                    id,
                    SimulationCommand::SetFidelity(SimFidelity::fast_auton()),
                ),
            );
        });
        ui.toggle(&mut f.thermal_simulation, "Motor heat");
        ui.toggle(&mut f.battery_simulation, "Battery drain");
        ui.toggle(&mut f.wheel_slip, "Wheel slip");
        ui.toggle(&mut f.sensor_noise, "Sensor noise");
        ui.toggle(&mut f.motor_current_limit, "Current limits");
        ui.toggle(&mut f.drag_and_stiction, "Friction & drag");
        let next = *f;
        if old != next && !self.locked() {
            if let Some(bridge) = &self.bridge {
                bridge.send(SimCommand::Fidelity(next));
            }
        }
    }
}
