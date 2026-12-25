use ozton_sim_core::{competition::MatchTiming, FieldRegistry, MatchMode, SimFidelity};

use super::{field_display_name, ipc::SimCommand, route_display_name, Sim, SimMode};
use crate::Form;

const M_TO_IN: f64 = 39.3701;

#[derive(Default)]
pub(super) struct Practice {
    pub alliance: Option<&'static str>,
    pub starts: std::collections::BTreeMap<String, [f64; 3]>,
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

    pub fn match_time_left_s(&self, time_s: f64) -> Option<f64> {
        let timing = self.practice.active?;
        let (_, remaining) = timing.phase((time_s * 1000.0).round() as u64);
        Some(remaining.map_or(0.0, |ms| ms as f64 / 1000.0))
    }

    pub(super) fn locked_summary(&self, ui: &mut Form) {
        let field_label = field_display_name(self.effective_field_id());
        let mode_label = match self.mode {
            SimMode::Autonomous => "Auton",
            SimMode::Driver => "Driver",
            SimMode::Disabled => "Off",
            SimMode::Match => "Match",
        };
        let alliance_label = self
            .practice
            .alliance
            .map(|a| format!(" · {a}"))
            .unwrap_or_default();
        let start_label = if self.practice.custom {
            "Custom".to_owned()
        } else {
            route_display_name(&self.route)
        };
        let [x, y, h] = self.start_pose();
        ui.panel(|ui| {
            ui.row(|ui| {
                ui.strong("Run settings");
                ui.weak("· Locked");
            });
            ui.row(|ui| {
                ui.weak("Field");
                ui.label(field_label);
            });
            ui.row(|ui| {
                ui.weak("Mode");
                ui.label(format!("{mode_label}{alliance_label}"));
            });
            ui.row(|ui| {
                ui.weak("Start");
                ui.label(format!(
                    "{start_label} · {:.1}\", {:.1}\", {:.0}°",
                    x * M_TO_IN,
                    y * M_TO_IN,
                    h.to_degrees()
                ));
            });
            #[cfg(unix)]
            if let Some(path) = &self.sd_directory {
                ui.row(|ui| {
                    ui.weak("SD card");
                    ui.label(path.display().to_string());
                });
            }
            ui.weak("Start a new Simulation to change field or run settings.");
        });
    }

    pub(super) fn mode_and_start(&mut self, ui: &mut Form) {
        let p = ui.p;
        // Mode selector (always visible, unmistakable)
        ui.panel(|ui| {
            ui.weak("Start mode");
            ui.segmented(|ui| {
                ui.seg(
                    &mut self.mode,
                    SimMode::Driver,
                    "Driver",
                    p.blue,
                    gpui::rgb(0xFFFFFF),
                );
                ui.seg(
                    &mut self.mode,
                    SimMode::Autonomous,
                    "Auton",
                    p.green,
                    gpui::rgb(0x121317),
                );
                ui.seg(
                    &mut self.mode,
                    SimMode::Match,
                    "Match",
                    p.accent,
                    p.on_action,
                );
                ui.seg(
                    &mut self.mode,
                    SimMode::Disabled,
                    "Off",
                    p.yellow,
                    gpui::rgb(0x121317),
                );
            });
            let mode = FieldRegistry::builtin(self.effective_field_id()).map(|l| l.mode);
            if mode == Some(MatchMode::HeadToHead) {
                ui.row(|ui| {
                    ui.label("Alliance");
                    ui.choice(&mut self.practice.alliance, None, "Route");
                    ui.choice(&mut self.practice.alliance, Some("red"), "Red");
                    ui.choice(&mut self.practice.alliance, Some("blue"), "Blue");
                });
            }
            if self.mode == SimMode::Match {
                ui.separator();
                super::timing::controls(self.game, ui, mode, &mut self.practice.timing);
            }
        });

        // Route selection; starting pose is set directly on the field by dragging the robot.
        ui.panel(|ui| {
            let active_label = if self.practice.custom {
                "Custom".to_owned()
            } else {
                route_display_name(&self.route)
            };
            ui.row(|ui| {
                ui.strong("Start position");
                ui.weak(format!("· {active_label}"));
            });
            ui.row(|ui| {
                for route in &self.available_routes.clone() {
                    let selected = !self.practice.custom && &self.route == route;
                    if ui.action(true, selected, route_display_name(route)) {
                        self.select_route(route);
                        if let Some([x, y, h]) = self.practice.starts.get(route).copied() {
                            self.practice.pose = [x, y, h.to_degrees()];
                        }
                    }
                }
            });
            ui.weak(
                "Drag the robot on the field to move it, or drag its front handle to rotate (Shift snaps 15°).",
            );
            if self.practice.custom && ui.button("Reset to route") {
                self.practice.custom = false;
                if let Some([x, y, h]) = self.practice.starts.get(&self.route).copied() {
                    self.practice.pose = [x, y, h.to_degrees()];
                }
            }
        });
    }

    pub(super) fn physics_settings(&mut self, ui: &mut Form) {
        let f = &mut self.practice.fidelity;
        let old = *f;
        ui.row(|ui| {
            if ui.button("Realistic") {
                *f = SimFidelity::realistic();
            }
            if ui.button("Fast auton") {
                *f = SimFidelity::fast_auton();
            }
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
    fn start_pose_clamps_normalizes_and_respects_lock() {
        let mut sim = Sim::default();
        assert!(!sim.locked());
        assert!(sim.set_start_pose(2.5, -3.0, 1.5 * std::f64::consts::PI));
        let [x, y, h] = sim.start_pose();
        assert!((x - 1.83).abs() < 1e-6);
        assert!((y + 1.83).abs() < 1e-6);
        assert!((h + std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        assert!(!sim.set_start_pose(f64::NAN, 0.0, 0.0));

        sim.run_locked = true;
        assert!(sim.locked());
        assert!(!sim.set_start_pose(0.0, 0.0, 0.0));
        let [lx, ly, _] = sim.start_pose();
        assert!((lx - 1.83).abs() < 1e-6);
        assert!((ly + 1.83).abs() < 1e-6);
    }
}
