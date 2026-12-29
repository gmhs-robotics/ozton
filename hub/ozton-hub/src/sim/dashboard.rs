use ozton_simulator::SimHardwareStats;

use super::{
    field_control::{session, SimulationCommand},
    ipc::HardwareReadings,
    Sim,
};
use crate::Form;

impl Sim {
    pub(crate) fn hardware_panel(&self, ui: &mut Form, id: u64) {
        let Some(status) = self.status() else { return };
        let Some(stats) = &status.stats else { return };
        let hardware = &status.hardware;
        let fault = stats.battery_dead
            || !stats.brain_powered
            || hardware
                .motors
                .values()
                .any(|m| m.over_temp || m.current_limited)
            || stats
                .cables
                .iter()
                .any(|(_, c)| c.broken || c.unresolved || !c.derailed.is_empty());
        if fault {
            self.dashboard(ui, id, stats, hardware);
        } else {
            ui.collapsing("Robot health", |ui| self.dashboard(ui, id, stats, hardware));
        }
    }

    fn dashboard(
        &self,
        ui: &mut Form,
        id: u64,
        stats: &SimHardwareStats,
        hardware: &HardwareReadings,
    ) {
        let p = ui.p;
        for (id, cable) in &stats.cables {
            ui.row(|ui| {
                ui.strong(id);
                if cable.broken {
                    ui.colored_label(p.red, "Broken");
                } else if cable.unresolved {
                    ui.colored_label(p.red, "Cannot resolve string");
                } else if cable.slack_m > 0.0 {
                    ui.colored_label(p.yellow, format!("{:.1} mm slack", cable.slack_m * 1000.0));
                } else {
                    ui.monospace(format!("{:.2} N", cable.tension_n));
                }
                for n in &cable.derailed {
                    ui.colored_label(p.red, format!("Off pulley {n}"));
                }
            });
        }
        let low = stats.battery_dead || !stats.brain_powered;
        let over_temp = hardware.motors.values().any(|m| m.over_temp);
        let limited = hardware.motors.values().any(|m| m.current_limited);
        if hardware.battery_capacity.is_none() && !low && !over_temp && !limited {
            return;
        }
        ui.panel(|ui| {
            if let Some(capacity) = hardware.battery_capacity {
                let color = if low {
                    p.red
                } else if capacity < 0.2 {
                    p.yellow
                } else {
                    p.green
                };
                ui.row(|ui| {
                    ui.weak("Battery");
                    ui.colored_label(color, format!("{:.0}%", capacity * 100.0));
                });
                ui.progress(capacity as f32);
            }
            if low {
                ui.colored_label(p.red, "Power off · Recharge to continue");
            } else if over_temp {
                ui.colored_label(p.yellow, "Motor over-temp");
            } else if limited {
                ui.colored_label(p.yellow, "Current limited");
            }
            if self.bridge.is_some() {
                ui.row(|ui| {
                    ui.command_button(
                        self.running(),
                        false,
                        "Recharge",
                        session(id, SimulationCommand::Recharge),
                    );
                    ui.command_button(
                        self.running(),
                        false,
                        "Cool",
                        session(id, SimulationCommand::Cool),
                    );
                });
            }
        });
    }
}
