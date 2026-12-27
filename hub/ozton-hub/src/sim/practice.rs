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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn event_setup_tracks_the_game_layout_and_keeps_single_route_projects_usable() {
        let mut sim = Sim::default();
        sim.available_routes = vec!["default".into(), "skills".into()];
        sim.select_event(MatchMode::DriverSkills);
        assert_eq!(sim.route, "skills");
        assert_eq!(sim.layout_id, "override_skills");
        assert_eq!(sim.practice.timing.autonomous_s, 0);
        assert_eq!(sim.practice.timing.driver_s, 60);
        sim.select_event(MatchMode::CodingSkills);
        assert_eq!(sim.practice.timing.driver_s, 0);
        assert_eq!(sim.practice.timing.autonomous_s, 60);
        sim.select_event(MatchMode::HeadToHead);
        assert_eq!(sim.route, "default");
        assert_eq!(sim.layout_id, "override_match");
        assert_eq!(sim.practice.timing, MatchTiming::default());
        sim.available_routes.truncate(1);
        sim.select_event(MatchMode::DriverSkills);
        assert_eq!(sim.route, "default");
        assert_eq!(sim.layout_id, "override_skills");
        sim.select_event(MatchMode::Practice);
        assert!(sim.mode == SimMode::Driver);
        assert_eq!(sim.layout_id, "override_skills");
    }

    #[test]
    fn countdown_rounds_up_and_reset_preserves_setup() {
        use ozton_sim_core::competition::MatchStage;
        let mut sim = Sim::default();
        sim.select_event(MatchMode::HeadToHead);
        sim.practice.timing.driver_s = 10;
        sim.practice.active = Some(sim.practice.timing);
        sim.practice.alliance = Some("blue");
        assert_eq!(sim.match_clock(2.999), Some((MatchStage::Ready, 1)));
        assert_eq!(sim.match_clock(3.), Some((MatchStage::Autonomous, 15)));
        assert_eq!(sim.match_clock(18.), Some((MatchStage::Intermission, 3)));
        assert_eq!(sim.match_clock(21.), Some((MatchStage::Driver, 10)));
        assert_eq!(sim.match_clock(31.), Some((MatchStage::Complete, 0)));
        sim.reset_run();
        assert!(sim.match_clock(0.).is_none());
        assert_eq!(sim.practice.timing.driver_s, 10);
        assert_eq!(sim.practice.alliance, Some("blue"));
    }

    #[test]
    fn start_pose_clamps_normalizes_and_respects_lock() {
        let mut sim = Sim::default();
        assert!(!sim.locked());
        assert!(sim.set_start_pose(2.5, -3.0, 1.5 * std::f64::consts::PI));
        let [x, y, h] = sim.start_pose();
        assert!((x - 1.83).abs() < 1e-6);
        assert!((y + 1.83).abs() < 1e-6);
        assert!((h + std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        assert!(!sim.set_start_pose(f64::NAN, 0.0, 0.0));

        let (tx, rx) = std::sync::mpsc::channel();
        let token = tokio_util::sync::CancellationToken::new();
        sim.build = Some(super::super::SimBuild {
            cancel: token.clone().drop_guard(),
            rx,
            progress: Default::default(),
        });
        drop(tx);
        assert!(sim.locked());
        assert!(!sim.set_start_pose(0.0, 0.0, 0.0));
        let [lx, ly, _] = sim.start_pose();
        assert!((lx - 1.83).abs() < 1e-6);
        assert!((ly + 1.83).abs() < 1e-6);
        assert!(!token.is_cancelled());
        drop(sim);
        assert!(token.is_cancelled());
    }
}
