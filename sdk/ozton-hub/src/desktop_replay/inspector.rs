//! Recorded port telemetry, series and event inspection.
use egui_macroquad::egui as eg;
use ozton_analysis::analysis;
use serde_json::Value;

use super::Replay;
use crate::{log::Session, scene, theme};

impl Replay {
    pub fn inspector(&mut self, ui: &mut eg::Ui, s: &Session, report: &Value) {
        let p = theme::Palette::from_ui(ui);
        ui.heading("Recording inspector");
        theme::tabs(
            ui,
            &mut self.tab,
            &["Motion", "Brain", "Graphs", "Events", "Records", "Run"],
        );
        ui.add(
            eg::TextEdit::singleline(&mut self.filter)
                .hint_text("Filter series, events, or records…"),
        );
        let filter = self.filter.to_lowercase();
        eg::ScrollArea::vertical().show(ui, |ui| match self.tab {
            0 => self.motion_inspector(ui, s),
            1 => {
                theme::metric(ui, "Replay cursor", &format!("{:.3}s", self.t), p.accent);
                let registered = s.latest("LOCALIZATION_REGISTER", self.t).is_some();
                ui.colored_label(
                    if registered { p.green } else { p.yellow },
                    if registered {
                        "Field registered"
                    } else {
                        "Field position unregistered"
                    },
                );
                ui.heading("Smart ports");
                eg::Grid::new("port_grid").num_columns(7).show(ui, |ui| {
                    for port in 1u8..=21 {
                        let row = s
                            .port_streams
                            .get(&port)
                            .into_iter()
                            .flatten()
                            .filter_map(|k| s.latest(k, self.t))
                            .max_by(|a, b| a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0)));
                        let color = match row {
                            Some(r) if self.t - r.time.unwrap_or(self.t) > 1.0 => p.dim,
                            Some(r) if r.text("read_ok") == "false" => p.red,
                            Some(r) if r.kind == "MOTOR" => p.blue,
                            Some(_) => p.green,
                            None => p.dimmer,
                        };
                        ui.add(
                            eg::Button::new(eg::RichText::new(format!("{port:02}")).color(color))
                                .fill(p.deep)
                                .stroke(eg::Stroke::new(1.0_f32, color))
                                .min_size(eg::vec2(32.0, 30.0)),
                        )
                        .on_hover_text(
                            row.map(|r| r.kind.clone()).unwrap_or("No telemetry".into()),
                        );
                        if port % 7 == 0 {
                            ui.end_row();
                        }
                    }
                });
                for kind in ["BATTERY", "LOCALIZATION", "TRACKING_UPDATE", "MCL"] {
                    ui.collapsing(kind, |ui| {
                        if let Some(r) = s.latest(kind, self.t) {
                            for (k, v) in &r.fields {
                                ui.label(format!("{k}: {v}"));
                            }
                        } else {
                            ui.label("No sample");
                        }
                    });
                }
                ui.heading("Measured ranges");
                for index in 0..4 {
                    if let Some(r) =
                        s.latest(&format!("LOCALIZATION_RANGE [index={index}]"), self.t)
                    {
                        let c = scene::range_color(&index.to_string());
                        ui.colored_label(
                            eg::Color32::from_rgb(
                                (c.r * 255.0) as u8,
                                (c.g * 255.0) as u8,
                                (c.b * 255.0) as u8,
                            ),
                            format!("{index}: {} m · {}", r.text("distance_m"), r.text("status")),
                        );
                    }
                }
            }
            2 => {
                ui.label("Select numeric channels to display in the timeline.");
                for key in s
                    .series
                    .keys()
                    .filter(|k| k.to_lowercase().contains(&filter))
                {
                    let mut selected = self.pinned.contains(key);
                    if ui.checkbox(&mut selected, key).changed() {
                        if selected {
                            self.pinned.push(key.clone());
                        } else {
                            self.pinned.retain(|p| p != key);
                        }
                    }
                }
            }
            3 => {
                for &idx in &s.event_indices {
                    let r = &s.rows[idx];
                    let title = analysis::event_title(r);
                    if !filter.is_empty() && !title.to_lowercase().contains(&filter) {
                        continue;
                    }
                    if ui
                        .button(format!("{:.3}  {title}", r.time.unwrap_or(0.0)))
                        .clicked()
                    {
                        self.t = r.time.unwrap_or(0.0);
                        self.play = false;
                    }
                }
            }
            4 => {
                for key in s
                    .streams
                    .keys()
                    .filter(|k| k.to_lowercase().contains(&filter))
                    .take(self.record_limit)
                {
                    if let Some(r) = s.latest(key, self.t) {
                        ui.collapsing(key, |ui| {
                            for (k, v) in &r.fields {
                                ui.label(format!("{k}: {v}"));
                            }
                        });
                    }
                }
                if ui.button("Show more streams").clicked() {
                    self.record_limit += 200;
                }
            }
            _ => crate::value_ui(ui, report),
        });
    }
    fn motion_inspector(&mut self, ui: &mut eg::Ui, s: &Session) {
        let p = theme::Palette::from_ui(ui);
        let Some(id) = s.active_path_id(self.t) else {
            ui.label("Waiting for a firmware PATH_PLAN record.");
            return;
        };
        ui.heading(format!("Path {id}"));
        let plan = s.latest("PATH_PLAN", self.t);
        let tick = s
            .latest("PATH_TICK", self.t)
            .filter(|r| r.num("path_id") == Some(id as f64));
        let end = s
            .latest("PATH_END", self.t)
            .filter(|r| r.num("path_id") == Some(id as f64));
        if let Some(end) = end {
            let success = end.text("state") == "complete";
            ui.colored_label(
                if success { p.green } else { p.red },
                format!("{} {}", end.text("state"), end.text("reason")),
            );
        } else {
            ui.colored_label(p.accent, "Executing / awaiting completion");
        }
        if let Some(plan) = plan {
            if let (Some(length), Some(progress)) =
                (plan.num("length_m"), tick.and_then(|r| r.num("progress_m")))
            {
                ui.add(
                    eg::ProgressBar::new((progress / length.max(0.001)).clamp(0.0, 1.0) as f32)
                        .text(format!("{progress:.3} / {length:.3} m")),
                );
            }
            if let Some(duration) = plan.num("duration_s") {
                ui.label(format!("Nominal duration: {duration:.3} s"));
            }
        }
        if let Some(tick) = tick {
            let items: Vec<_> = [
                ("Cross-track", "cross_m", 1000.0, "mm"),
                ("Pos error", "error_m", 1000.0, "mm"),
                (
                    "Heading err",
                    "heading_error_rad",
                    180.0 / std::f64::consts::PI,
                    "deg",
                ),
                ("Forward vel", "forward_mps", 1.0, "m/s"),
                ("Left req", "requested_left_mps", 1.0, "m/s"),
                ("Right req", "requested_right_mps", 1.0, "m/s"),
                ("Control dt", "dt_us", 0.001, "ms"),
            ]
            .into_iter()
            .filter_map(|(label, key, scale, unit)| {
                let value = tick.num(key)?;
                Some((label, format!("{:.2} {unit}", value * scale)))
            })
            .collect();
            let col_w = ((ui.available_width() - 8.0) * 0.5).max(100.0);
            eg::Grid::new("motion_kpis")
                .num_columns(2)
                .spacing([6.0, 6.0])
                .min_col_width(col_w)
                .max_col_width(col_w)
                .show(ui, |ui| {
                    for (idx, (label, formatted)) in items.iter().enumerate() {
                        theme::compact_metric(ui, label, formatted, p.accent);
                        if idx % 2 == 1 {
                            ui.end_row();
                        }
                    }
                });
        }
        ui.horizontal_wrapped(|ui| {
            for (label, keys) in [
                (
                    "Tracking error",
                    &[
                        "PATH_TICK.cross_m",
                        "PATH_TICK.error_m",
                        "PATH_TICK.heading_error_rad",
                    ][..],
                ),
                (
                    "Wheel commands",
                    &[
                        "PATH_TICK.requested_left_mps",
                        "PATH_TICK.requested_right_mps",
                        "PATH_TICK.left_mps",
                        "PATH_TICK.right_mps",
                    ][..],
                ),
                (
                    "Velocity",
                    &[
                        "PATH_TICK.forward_mps",
                        "PATH_TICK.lateral_mps",
                        "PATH_TICK.yaw_radps",
                    ][..],
                ),
            ] {
                if ui.button(label).clicked() {
                    self.pinned = keys
                        .iter()
                        .filter(|k| s.series.contains_key(**k))
                        .map(|k| (*k).to_owned())
                        .collect();
                }
            }
        });
        let reference = s.path_samples(id);
        ui.label(format!("{} recorded reference samples", reference.len()));
        let speed: Vec<[f64; 2]> = reference
            .iter()
            .filter_map(|r| Some([r.num("progress_m")?, r.num("speed_mps")?]))
            .collect();
        let actual: Vec<[f64; 2]> = s
            .streams
            .get("PATH_TICK")
            .into_iter()
            .flatten()
            .filter_map(|&i| s.rows.get(i))
            .filter(|r| r.time.is_some_and(|t| t <= self.t) && r.num("path_id") == Some(id as f64))
            .filter_map(|r| Some([r.num("progress_m")?, r.num("forward_mps")?.abs()]))
            .collect();
        if speed.len() > 1 || actual.len() > 1 {
            ui.small("Speed vs distance · planned (blue), measured magnitude (green)");
            egui_plot::Plot::new("path_speed_progress")
                .height(145.0)
                .show(ui, |plot| {
                    plot.line(
                        egui_plot::Line::new(egui_plot::PlotPoints::from(speed)).color(p.blue),
                    );
                    plot.line(
                        egui_plot::Line::new(egui_plot::PlotPoints::from(actual)).color(p.green),
                    );
                });
        }
    }
}
