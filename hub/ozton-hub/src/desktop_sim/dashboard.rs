use ozton_sim_core::SimHardwareStats;

use super::{
    ipc::{HardwareReadings, SimCommand},
    Sim,
};
use crate::{
    theme::{self},
    Form,
};

impl Sim {
    pub(super) fn dashboard(
        &self,
        ui: &mut Form,
        stats: &SimHardwareStats,
        hardware: &HardwareReadings,
    ) {
        let p = ui.p;
        theme::inspector_eyebrow(ui, "ROBOT POWER");
        let low = stats.battery_dead || !stats.brain_powered;
        if let Some(capacity) = hardware.battery_capacity {
            let color = if low {
                p.red
            } else if capacity < 0.2 {
                p.yellow
            } else {
                p.green
            };
            ui.colored_label(color, format!("{:.1}% battery", capacity * 100.0));
            ui.progress(capacity as f32);
        }
        if low {
            ui.colored_label(p.red, "Brain power off · Recharge to resume");
        }
        ui.row(|ui| {
            if let Some(bridge) = &self.bridge {
                if ui.button("Recharge battery") {
                    bridge.send(SimCommand::Recharge);
                }
                if ui.button("Cool motors") {
                    bridge.send(SimCommand::Cool);
                }
            }
        });

        theme::inspector_eyebrow(ui, "SIMULATOR · HOST PROCESS");
        if stats.memory_rss_kib != 0 {
            ui.label(format!(
                "CPU {:.0}%  ·  {:.1} MiB  ·  {:.2}×",
                stats.cpu_usage_pct,
                stats.memory_rss_kib as f64 / 1024.,
                stats.realtime_ratio
            ));
        } else {
            ui.label(format!(
                "CPU and memory unavailable  ·  {:.2}×",
                stats.realtime_ratio
            ));
        }

        if !hardware.motors.is_empty() {
            theme::inspector_eyebrow(ui, "MOTORS");
            ui.table("sim_motors", |ui| {
                for (port, reading) in &hardware.motors {
                    ui.label(format!("Port {port}"));
                    ui.colored_label(
                        if reading.over_temp { p.yellow } else { p.text },
                        reading
                            .temperature_c
                            .map_or_else(|| "—".into(), |value| format!("{value:.1} °C")),
                    );
                    ui.label(
                        reading
                            .current_a
                            .map_or_else(|| "—".into(), |value| format!("{value:.1} A")),
                    );
                    if reading.current_limited {
                        ui.colored_label(p.yellow, "Current limited");
                    } else {
                        ui.label(
                            reading
                                .rpm
                                .map_or_else(|| "—".into(), |value| format!("{value:.0} rpm")),
                        );
                    }
                    ui.end_row();
                }
            });
        }

        ui.separator();
    }
}
