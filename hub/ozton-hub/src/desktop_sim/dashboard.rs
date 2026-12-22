use eframe::egui as eg;
use ozton_sim_core::SimHardwareStats;

use super::{ipc::SimCommand, Sim};
use crate::theme::{self, Palette};

impl Sim {
    pub(super) fn dashboard(&self, ui: &mut eg::Ui, stats: &SimHardwareStats) {
        let p = Palette::from_ui(ui);
        theme::inspector_eyebrow(ui, "ROBOT POWER");
        let low = stats.battery_dead || !stats.brain_powered;
        let color = if low {
            p.red
        } else if stats.battery_capacity_pct < 20.0 {
            p.yellow
        } else {
            p.green
        };
        ui.add(
            eg::ProgressBar::new(stats.battery_capacity_pct as f32 / 100.0)
                .fill(color)
                .text(format!(
                    "{:.0}%   ·   {:.1} V   ·   {:.1} A",
                    stats.battery_capacity_pct, stats.battery_v, stats.battery_current_a
                )),
        );
        if low {
            ui.colored_label(p.red, "Brain power off · Recharge to resume");
        }
        ui.horizontal(|ui| {
            if let Some(bridge) = &self.bridge {
                if ui.button("Recharge battery").clicked() {
                    bridge.send(SimCommand::Recharge);
                }
                if ui.button("Cool motors").clicked() {
                    bridge.send(SimCommand::Cool);
                }
            }
        });
        ui.add_space(6.0);
        theme::inspector_eyebrow(ui, "SIMULATOR · HOST PROCESS");
        if stats.memory_rss_kib != 0 {
            ui.label(format!(
                "CPU {:.0}%  ·  {:.1} MiB  ·  {:.2}×",
                stats.cpu_usage_pct,
                stats.memory_rss_kib as f64 / 1024.,
                stats.realtime_ratio
            ))
            .on_hover_text(format!(
                "100% uses one core. Physics step averages {:.0} µs.",
                stats.sim_step_us
            ));
        } else {
            ui.label(format!(
                "CPU and memory unavailable  ·  {:.2}×",
                stats.realtime_ratio
            ));
        }
        ui.add_space(6.0);
        theme::inspector_eyebrow(ui, "MOTORS");
        eg::Grid::new("sim_motors")
            .min_col_width(36.)
            .striped(true)
            .show(ui, |ui| {
                for m in &stats.motors {
                    ui.label(format!("Port {}", m.port)).on_hover_text(&m.name);
                    ui.colored_label(
                        if m.thermal_level >= 4 {
                            p.red
                        } else if m.over_temp {
                            p.yellow
                        } else {
                            p.text
                        },
                        format!("{:.1} °C", m.temperature_c),
                    );
                    ui.label(format!("{:.1} A", m.current_a));
                    ui.label(match m.thermal_level {
                        1 => "50% limit".into(),
                        2 => "25% limit".into(),
                        3 => "12.5% limit".into(),
                        4 => "Shut down".into(),
                        _ => format!("{:.0} rpm", m.velocity_rpm),
                    });
                    ui.end_row();
                }
            });
        ui.add_space(6.0);
        ui.separator();
    }
}
