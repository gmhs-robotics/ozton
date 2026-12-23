use ozton_sim_core::{competition::MatchTiming, FieldRegistry, MatchMode, SimFidelity};

use super::{ipc::SimCommand, route_display_name, Sim, SimMode};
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
        let [width, height] = ozton_sim_core::games::ProjectGame::default().half_extents_m();
        let x = x_m.clamp(-width, width);
        let y = y_m.clamp(-height, height);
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
                super::timing::controls(ui, mode, &mut self.practice.timing);
            }
        });

        // Starting position card (always visible so drivers can immediately find and set it!)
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
            ui.row(|ui| {
                for (name, pose) in [
                    ("Left", [-1.2, 0.0, -90.0]),
                    ("Center", [0.0, 0.0, 0.0]),
                    ("Right", [1.2, 0.0, 90.0]),
                ] {
                    let active = self.practice.custom
                        && (self.practice.pose[0] - pose[0]).abs() < 0.01
                        && (self.practice.pose[1] - pose[1]).abs() < 0.01
                        && (self.practice.pose[2] - pose[2]).abs() < 0.5;
                    if ui.action(true, active, name) {
                        self.practice.custom = true;
                        self.practice.pose = pose;
                    }
                }
            });
            // Sync displayed values to the selected preset unless custom override is active.
            let display = if self.practice.custom {
                self.practice.pose
            } else {
                let [x, y, h] = self.start_pose();
                [x, y, h.to_degrees()]
            };
            let mut x_m = display[0];
            let mut y_m = display[1];
            let mut h_rad = display[2].to_radians();
            if ui.pose2d_field(
                "Pose (X, Y, Heading)",
                &mut x_m,
                &mut y_m,
                &mut h_rad,
                crate::desktop_shell::form::units::LengthUnit::In,
            ) {
                self.practice.custom = true;
                self.practice.pose = [x_m, y_m, h_rad.to_degrees()];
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
        if old != *f {
            if let Some(bridge) = &self.bridge {
                bridge.send(SimCommand::Fidelity(*f));
            }
        }
    }
}
