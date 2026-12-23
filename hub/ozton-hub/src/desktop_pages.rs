//! Run library and desktop preferences.
use crate::{prefs_path, theme, App, Form};

impl App {
    pub(crate) fn runs_ui(&mut self, ui: &mut Form) {
        theme::section(
            ui,
            "Run library",
            "Browse the project’s recordings or open a standalone log.",
        );
        ui.enabled(!self.recordings.busy(), |ui| {
            ui.row(|ui| {
                if ui.primary("Open recording…") {
                    self.open_recording();
                }
                if ui.enabled_action(self.project.is_some(), "Import recordings…") {
                    self.import_dialog();
                }
                if ui.enabled_action(self.project.is_some(), "Refresh") {
                    self.refresh_runs();
                }
            });
        });
        if let Some(root) = self.root().map(std::path::Path::to_path_buf) {
            let runs_dir = root.join("runs");
            let mut dir_text = runs_dir.display().to_string();
            ui.row(|ui| {
                ui.label("Log directory:");
                ui.text(&mut dir_text, "");
                if ui.button("Copy path") {
                    if crate::clipboard::set_text(&dir_text) {
                        self.succeed("Runs directory path copied");
                    } else {
                        self.fail("Clipboard unavailable");
                    }
                }
                if ui.button("Open folder") {
                    crate::clipboard::open_folder(&runs_dir);
                }
            });
        }
        ui.panel(|ui| {
            ui.heading("Project recordings");
            if self.runs.is_empty() {
                ui.label(if self.project.is_some() {
                    "Import logs to add them to the library."
                } else {
                    "Open a project to view its run library."
                });
                return;
            }
            ui.text(&mut self.run_filter, "Filter by filename…");
            let filter = self.run_filter.to_lowercase();
            let rows = self
                .runs
                .iter()
                .filter_map(|entry| {
                    let name = entry.path.file_name()?.to_string_lossy();
                    name.to_lowercase()
                        .contains(&filter)
                        .then_some((name, entry))
                })
                .collect::<Vec<_>>();
            if rows.is_empty() {
                ui.label("No matching recordings");
            }
            let mut selected = None;
            let mut to_delete = None;
            for (name, entry) in &rows {
                let is_live_capture = self.field.capture_active(&entry.path);
                ui.scope(&entry.path, |ui| {
                    ui.row(|ui| {
                        if ui.action(
                            !self.recordings.busy(),
                            self.field.opened_path(&entry.path),
                            name,
                        ) {
                            selected = Some(entry.path.clone());
                        }
                        if ui.button("Copy path") {
                            crate::clipboard::set_text(&entry.path.display().to_string());
                        }
                        if ui.enabled_action(!self.recordings.busy() && !is_live_capture, "Delete")
                        {
                            to_delete = Some(entry.path.clone());
                        }
                        let size = if entry.bytes < 1024 * 1024 {
                            format!("{:.1} KiB", entry.bytes as f64 / 1024.0)
                        } else {
                            format!("{:.1} MiB", entry.bytes as f64 / (1024.0 * 1024.0))
                        };
                        ui.label(size);
                    })
                });
            }
            if let Some(path) = to_delete {
                match std::fs::remove_file(&path) {
                    Ok(()) => {
                        self.field.close_recordings_at(&path);
                        self.refresh_runs();
                        self.succeed(format!(
                            "Deleted {}",
                            path.file_name()
                                .map(|n| n.to_string_lossy().into_owned())
                                .unwrap_or_else(|| path.display().to_string())
                        ));
                    }
                    Err(e) => self.fail(format!("Could not delete {}: {e}", path.display())),
                }
            }
            if let Some(path) = selected {
                self.load_run(path);
            }
        });
    }
    pub(crate) fn settings_ui(&mut self, ui: &mut Form) {
        theme::section(
            ui,
            "Settings",
            "Set the desktop appearance and find the local agent command.",
        );
        let changed = ui.panel(|ui| {
            ui.heading("Appearance");
            let mut changed = ui.toggle(&mut self.prefs.light, "Light theme");
            let mut scale = self.prefs.ui_scale();
            if ui.number(&mut scale, Some(0.8..=2.0), "UI scale") {
                self.prefs.scale = Some(scale);
                changed = true;
            }
            if ui.button("Reset scale") {
                self.prefs.scale = None;
                changed = true;
            }
            ui.label("Accent color");
            ui.row(|ui| {
                for (accent, name) in theme::Accent::ALL {
                    changed |= ui.choice(&mut self.prefs.accent, accent, name);
                }
            });
            ui.weak(format!("Preferences · {}", prefs_path().display()));
            changed
        });
        if changed {
            self.persist_preferences();
        }
        ui.panel(|ui| {
            ui.heading("Agent connection");
            ui.label(
                "The ozton-hub CLI exposes the same project and analysis tools over local MCP.",
            );
            ui.row(|ui| {
                ui.monospace("ozton-cli mcp");
                if ui.button("Copy command") {
                    crate::clipboard::set_text("ozton-cli mcp");
                    self.succeed("MCP command copied");
                }
            });
        });
    }
}
