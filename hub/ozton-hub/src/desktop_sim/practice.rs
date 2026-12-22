use eframe::egui as eg;
use ozton_sim_core::{competition::MatchTiming, SimFidelity};

#[cfg(unix)]
use super::ipc::SimCommand;
use super::{route_display_name, Sim, SimMode};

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

    pub(super) fn setup(&mut self, ui: &mut eg::Ui) {
        ui.add_enabled_ui(!self.running() && !self.building(), |ui| {
            let label = if self.practice.custom {
                "Custom".into()
            } else {
                route_display_name(&self.route)
            };
            ui.menu_button(format!("Start · {label}"), |ui| {
                ui.label("Route preset");
                for route in &self.available_routes {
                    if ui
                        .selectable_value(&mut self.route, route.clone(), route_display_name(route))
                        .clicked()
                    {
                        self.practice.custom = false;
                    }
                }
                ui.separator();
                ui.label("Practice positions");
                ui.horizontal(|ui| {
                    for (name, pose) in [
                        ("West", [-1.2, 0., -90.]),
                        ("Center", [0.; 3]),
                        ("East", [1.2, 0., 90.]),
                    ] {
                        if ui.button(name).clicked() {
                            self.practice.custom = true;
                            self.practice.pose = pose;
                        }
                    }
                });
                ui.checkbox(&mut self.practice.custom, "Override field position");
                ui.add_enabled_ui(self.practice.custom, |ui| {
                    for (i, label) in ["X · right", "Y · forward", "Heading"]
                        .into_iter()
                        .enumerate()
                    {
                        ui.horizontal(|ui| {
                            ui.label(label);
                            let angle = i == 2;
                            ui.add(
                                eg::DragValue::new(&mut self.practice.pose[i])
                                    .speed(if angle { 1.0 } else { 0.01 })
                                    .suffix(if angle { "°" } else { " m" }),
                            );
                        });
                    }
                });
                ui.small("Changes the physical start only. Firmware owns localization.");
            });
            eg::ComboBox::from_id_salt("sim_mode")
                .width(110.0)
                .selected_text(self.mode.label())
                .show_ui(ui, |ui| {
                    for m in [
                        SimMode::Disabled,
                        SimMode::Autonomous,
                        SimMode::Driver,
                        SimMode::Match,
                    ] {
                        ui.selectable_value(&mut self.mode, m, m.label());
                    }
                });
            if self.mode == SimMode::Match {
                ui.menu_button("Timers", |ui| {
                    let t = &mut self.practice.timing;
                    for (label, value) in [
                        ("Ready", &mut t.ready_s),
                        ("Autonomous", &mut t.autonomous_s),
                        ("Disabled", &mut t.intermission_s),
                        ("Driver", &mut t.driver_s),
                    ] {
                        ui.horizontal(|ui| {
                            ui.add(eg::DragValue::new(value).range(0..=3600).suffix(" s"));
                            ui.label(label);
                        });
                    }
                    ui.small("Zero skips a phase. Switching modes ends the timer.");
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
        ui.menu_button("Physics", |ui| {
            ui.horizontal(|ui| {
                if ui.button("Realistic").clicked() {
                    *f = SimFidelity::realistic();
                }
                if ui.button("Short auton").clicked() {
                    *f = SimFidelity::fast_auton();
                }
            });
            ui.separator();
            ui.checkbox(&mut f.thermal_simulation, "Motor heating and throttling");
            ui.checkbox(&mut f.battery_simulation, "Battery sag and discharge");
            ui.checkbox(&mut f.wheel_slip, "Longitudinal wheel slip");
            ui.checkbox(&mut f.sensor_noise, "Sensor noise");
            ui.checkbox(&mut f.motor_current_limit, "Motor current limits");
            ui.checkbox(&mut f.drag_and_stiction, "Drag and stiction");
            ui.small("Turning off heat or discharge resets that hardware to cool or full.");
        });
        #[cfg(unix)]
        if old != *f {
            if let Some(bridge) = &self.bridge {
                bridge.send(SimCommand::Fidelity(*f));
            }
        }
    }
}
