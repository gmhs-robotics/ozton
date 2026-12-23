use ozton_sim_core::{competition::MatchTiming, SimFidelity};

#[cfg(unix)]
use super::ipc::SimCommand;
use super::{route_display_name, Sim, SimMode};
use crate::Form;

#[derive(Default)]
pub(super) struct Practice {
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

    pub(super) fn setup(&mut self, ui: &mut Form) {
        ui.enabled(!self.running() && !self.building(), |ui| {
            let label = if self.practice.custom {
                "Custom".into()
            } else {
                route_display_name(&self.route)
            };
            ui.menu(format!("Start · {label}"), |ui| {
                ui.label("Route preset");
                for route in &self.available_routes {
                    if ui.choice(&mut self.route, route.clone(), route_display_name(route)) {
                        self.practice.custom = false;
                    }
                }
                ui.separator();
                ui.label("Practice positions");
                ui.row(|ui| {
                    for (name, pose) in [
                        ("West", [-1.2, 0., -90.]),
                        ("Center", [0.; 3]),
                        ("East", [1.2, 0., 90.]),
                    ] {
                        if ui.button(name) {
                            self.practice.custom = true;
                            self.practice.pose = pose;
                        }
                    }
                });
                ui.toggle(&mut self.practice.custom, "Override field position");
                ui.enabled(self.practice.custom, |ui| {
                    for (i, label) in ["X · right", "Y · forward", "Heading"]
                        .into_iter()
                        .enumerate()
                    {
                        ui.row(|ui| {
                            ui.label(label);
                            let angle = i == 2;
                            ui.number(
                                &mut self.practice.pose[i],
                                None,
                                if angle { "°" } else { " m" },
                            );
                        });
                    }
                });
                ui.weak("Changes the physical start only. Firmware owns localization.");
            });
            ui.menu(self.mode.label(), |ui| {
                for m in [
                    SimMode::Disabled,
                    SimMode::Autonomous,
                    SimMode::Driver,
                    SimMode::Match,
                ] {
                    ui.choice(&mut self.mode, m, m.label());
                }
            });
            if self.mode == SimMode::Match {
                ui.menu("Timers", |ui| {
                    let t = &mut self.practice.timing;
                    for (label, value) in [
                        ("Ready", &mut t.ready_s),
                        ("Autonomous", &mut t.autonomous_s),
                        ("Disabled", &mut t.intermission_s),
                        ("Driver", &mut t.driver_s),
                    ] {
                        ui.row(|ui| {
                            ui.number(value, Some(0..=3600), " s");
                            ui.label(label);
                        });
                    }
                    ui.weak("Zero skips a phase. Switching modes ends the timer.");
                });
            }
        });
        #[cfg(unix)]
        if self.running() {
            if let (Some(t), Some(s)) = (self.practice.active, self.status()) {
                let (_, remaining) = t.phase((s.time_s * 1000.0).round() as u64);
                ui.strong(remaining.map_or_else(
                    || "Match over".to_owned(),
                    |ms| format!("{:.1} s left", ms as f64 / 1000.0),
                ));
            }
        }
        let f = &mut self.practice.fidelity;
        let old = *f;
        ui.menu("Physics", |ui| {
            ui.row(|ui| {
                if ui.button("Realistic") {
                    *f = SimFidelity::realistic();
                }
                if ui.button("Short auton") {
                    *f = SimFidelity::fast_auton();
                }
            });
            ui.separator();
            ui.toggle(&mut f.thermal_simulation, "Motor heating and throttling");
            ui.toggle(&mut f.battery_simulation, "Battery sag and discharge");
            ui.toggle(&mut f.wheel_slip, "Longitudinal wheel slip");
            ui.toggle(&mut f.sensor_noise, "Sensor noise");
            ui.toggle(&mut f.motor_current_limit, "Motor current limits");
            ui.toggle(&mut f.drag_and_stiction, "Drag and stiction");
            ui.weak("Turning off heat or discharge resets that hardware to cool or full.");
        });
        #[cfg(unix)]
        if old != *f {
            if let Some(bridge) = &self.bridge {
                bridge.send(SimCommand::Fidelity(*f));
            }
        }
    }
}
