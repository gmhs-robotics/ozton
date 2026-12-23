//! Diagnostics and recorded-run comparisons.
use std::path::Path;

use ozton_analysis::analysis;

use crate::{theme, value_ui, write_json, App, Form, Page};

impl App {
    pub(crate) fn analysis_ui(&mut self, ui: &mut Form) {
        theme::section(
            ui,
            "Diagnostics",
            "Inspect recorded events, sensor health, and match activity.",
        );
        ui.row(|ui| {
            if ui.enabled_action(self.field.recording().is_some(), "Export JSON…") {
                self.export_report();
            }
            if ui.enabled_action(!self.recordings.busy(), "Compare recordings…") {
                self.compare_dialog();
            }
        });
        theme::tabs(
            ui,
            &mut self.analysis_tab,
            &[
                "Overview",
                "Timeline",
                "Sensor health",
                "Profiling",
                "Raw summary",
                "Compare",
            ],
        );
        if self.analysis_tab == 5 {
            ui.heading("Run comparison");
            if let Some(value) = &self.recordings.comparison {
                if ui.button("Export comparison…") {
                    if let Some(path) = rfd::FileDialog::new()
                        .set_file_name("run-comparison.json")
                        .save_file()
                    {
                        if let Err(e) = write_json(&path, value) {
                            ui.colored_label(ui.p.red, e);
                        }
                    }
                }
                if let Some(runs) = value["runs"].as_array() {
                    ui.table("comparison_table", |ui| {
                        for name in [
                            "Recording",
                            "Session",
                            "Duration",
                            "Rows",
                            "Warnings",
                            "Errors",
                            "Route outcomes",
                        ] {
                            ui.strong(name);
                        }
                        ui.end_row();
                        for r in runs {
                            if let Some(sessions) = r["sessions"].as_array() {
                                for (i, s) in sessions.iter().enumerate() {
                                    ui.label(
                                        r["path"]
                                            .as_str()
                                            .and_then(|p| Path::new(p).file_name())
                                            .and_then(|p| p.to_str())
                                            .unwrap_or("?"),
                                    );
                                    ui.label((i + 1).to_string());
                                    ui.label(format!(
                                        "{:.3} s",
                                        s["duration_s"].as_f64().unwrap_or(0.0)
                                    ));
                                    ui.label(s["decoded_rows"].to_string());
                                    ui.label(s["warnings"].to_string());
                                    ui.label(s["errors"].to_string());
                                    ui.label(
                                        s["routes"]
                                            .as_array()
                                            .map(|a| {
                                                a.iter()
                                                    .filter_map(|v| v["outcome"].as_str())
                                                    .collect::<Vec<_>>()
                                                    .join("; ")
                                            })
                                            .unwrap_or_default(),
                                    );
                                    ui.end_row();
                                }
                            }
                        }
                    });
                }
                ui.collapsing("Full comparison data", |ui| value_ui(ui, value));
            } else {
                ui.label("Select at least two logs. The comparison uses each run's recorded evidence, not simulated outcomes.");
            }
            return;
        }
        let Some((run, index)) = self.field.recording() else {
            ui.panel(|ui| {
                ui.heading("No active recording");
                ui.label("Open an Ozton log to inspect its sessions.");
                if ui.primary("Open recording…") {
                    self.open_recording();
                }
            });
            return;
        };
        let mut selected = index;
        let session_count = run.sessions.len();
        let run = std::sync::Arc::clone(run);
        ui.menu(format!("Session {}", selected + 1), |ui| {
            for i in 0..session_count {
                ui.choice(&mut selected, i, format!("Session {}", i + 1));
            }
        });
        if selected != index {
            if let Some(tab) = self.field.last_replay.and_then(|id| self.field.tab_mut(id)) {
                tab.select_recording_session(selected);
            }
        }
        let report = &run.reports[selected];
        match self.analysis_tab {
            0 => {
                let p = ui.p;
                ui.row(|ui| {
                    theme::metric(
                        ui,
                        "Duration",
                        &format!("{:.3}s", report["duration_s"].as_f64().unwrap_or(0.0)),
                        p.accent,
                    );
                    theme::metric(ui, "Records", &report["decoded_rows"].to_string(), p.text);
                    theme::metric(ui, "Warnings", &report["warnings"].to_string(), p.yellow);
                    theme::metric(ui, "Errors", &report["errors"].to_string(), p.red);
                });
                for key in ["mode_intervals", "routes", "registration", "build"] {
                    ui.collapsing(key, |ui| {
                        value_ui(ui, &report[key]);
                    });
                }
            }
            1 => {
                ui.text(&mut self.diagnostic_filter, "Filter events…");
                let s = &run.sessions[selected];
                let filter = self.diagnostic_filter.to_lowercase();
                for row in s.rows.iter().filter(|r| analysis::event(r)) {
                    let title = analysis::event_title(row);
                    if title.to_lowercase().contains(&filter) {
                        ui.row(|ui| {
                            if ui.button(format!("{:.3} s", row.time.unwrap_or(0.0))) {
                                if let Some(id) = self.field.last_replay {
                                    self.field.focus(id);
                                    if let Some(tab) = self.field.tab_mut(id) {
                                        tab.replay.seek(row.time.unwrap_or(0.0));
                                    }
                                    self.page = Page::Field;
                                }
                            }
                            ui.label(title);
                        });
                    }
                }
            }
            2 => {
                for key in [
                    "range_status_counts",
                    "distance_port_counts",
                    "localization_status_counts",
                ] {
                    ui.heading(key);
                    value_ui(ui, &report[key]);
                }
            }
            3 => value_ui(ui, &report["profile_peak_by_stage"]),
            _ => value_ui(ui, report),
        }
    }
}
