//! Recording reports shown alongside the Field viewport.
use std::{path::Path, sync::Arc};

use ozton_analysis::analysis;

use crate::{
    shell::commands::Command, theme, value_ui, workspaces::field::Source, write_json, App, Form,
};

impl App {
    pub(crate) fn replay_diagnostics(&mut self, ui: &mut Form, id: u64) {
        let Some(tab) = self.field.tab_mut(id) else {
            return;
        };
        let Source::Replay { run, index, loader } = &tab.source else {
            return;
        };
        let loading = loader.is_some();
        let (run, selected) = (Arc::clone(run), *index);
        ui.card_section("Recording diagnostics", false, |ui| {
            ui.command_button(
                true,
                false,
                "Export run report…",
                Command::ExportRecordingReport(id),
            );
            if loading {
                ui.weak("Loading recording…");
                return;
            }
            const SECTIONS: [&str; 5] = [
                "Overview",
                "Timeline",
                "Sensor health",
                "Profiling",
                "Raw summary",
            ];
            ui.menu(SECTIONS[self.diagnostic_tab], |ui| {
                for (index, title) in SECTIONS.into_iter().enumerate() {
                    ui.choice(&mut self.diagnostic_tab, index, title);
                }
            });
            let report = &run.reports[selected];
            match self.diagnostic_tab {
                0 => {
                    report_metrics(ui, report);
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
                    for &row_index in &s.event_indices {
                        let row = &s.rows[row_index];
                        let title = analysis::event_title(row);
                        if title.to_lowercase().contains(&filter) {
                            ui.scope(row_index, |ui| {
                                ui.row(|ui| {
                                    if let Some(time) = row.time {
                                        ui.command_button(
                                            true,
                                            false,
                                            format!("{time:.3} s"),
                                            Command::SeekField(Some(id), time),
                                        );
                                    }
                                    ui.label(title);
                                });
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
        });
    }

    pub(crate) fn export_recording_report_for_tab(&mut self, id: u64) {
        let Some(tab) = self.field.tabs.iter().find(|tab| tab.id == id) else {
            return;
        };
        let Source::Replay { run, loader, .. } = &tab.source else {
            return;
        };
        if loader.is_some() {
            self.fail("Wait for the recording to finish loading");
            return;
        }
        self.export_recording_report(&Arc::clone(run));
    }

    pub(crate) fn export_recording_comparison(&mut self) {
        let Some(value) = &self.recordings.comparison else {
            return;
        };
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name("run-comparison.json")
            .save_file()
        {
            if let Err(error) = write_json(&path, value) {
                self.fail(error);
            }
        }
    }

    pub(crate) fn run_comparison_ui(&mut self, ui: &mut Form) {
        ui.row(|ui| {
            ui.command_button(
                !self.recordings.busy(),
                false,
                "Compare recordings…",
                Command::CompareRecordings,
            );
            if self.recordings.comparison.is_some() {
                let label = if self.recordings.show_comparison {
                    "Hide comparison"
                } else {
                    "Show comparison"
                };
                ui.command_button(true, false, label, Command::ToggleRecordingComparison);
            }
        });
        if !self.recordings.show_comparison {
            return;
        }
        let Some(value) = &self.recordings.comparison else {
            return;
        };
        ui.heading("Run comparison");
        ui.command_button(
            true,
            false,
            "Export comparison…",
            Command::ExportRecordingComparison,
        );
        if let Some(runs) = value["runs"].as_array() {
            for run in runs {
                let name = run["path"]
                    .as_str()
                    .and_then(|path| Path::new(path).file_name())
                    .and_then(|name| name.to_str())
                    .unwrap_or("Recording");
                ui.strong(name);
                if let Some(sessions) = run["sessions"].as_array() {
                    for (index, session) in sessions.iter().enumerate() {
                        ui.label(format!("Session {}", index + 1));
                        report_metrics(ui, session);
                        if let Some(routes) = session["routes"].as_array() {
                            let outcomes = routes
                                .iter()
                                .filter_map(|route| route["outcome"].as_str())
                                .collect::<Vec<_>>()
                                .join(", ");
                            if !outcomes.is_empty() {
                                ui.label(format!("Route outcomes · {outcomes}"));
                            }
                        }
                    }
                }
            }
        }
        ui.collapsing("Full comparison data", |ui| value_ui(ui, value));
    }
}

fn report_metrics(ui: &mut Form, report: &serde_json::Value) {
    let p = ui.p;
    ui.row(|ui| {
        theme::metric(
            ui,
            "Duration",
            &format!("{:.3} s", report["duration_s"].as_f64().unwrap_or(0.0)),
            p.accent,
        );
        theme::metric(ui, "Records", &report["decoded_rows"].to_string(), p.text);
        theme::metric(ui, "Warnings", &report["warnings"].to_string(), p.yellow);
        theme::metric(ui, "Errors", &report["errors"].to_string(), p.red);
    });
}
