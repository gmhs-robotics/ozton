//! Run library and desktop preferences.
use egui_macroquad::egui as eg;

use crate::{prefs_path, theme, App};

impl App {
    pub(crate) fn runs_ui(&mut self, ui: &mut eg::Ui) {
        theme::section(
            ui,
            "Run library",
            "Browse the project’s recordings or open a standalone log.",
        );
        ui.add_enabled_ui(!self.recordings.busy(), |ui| {
            ui.horizontal_wrapped(|ui| {
                if theme::primary(ui, "Open recording…")
                    .on_hover_text("Open a log from any folder")
                    .clicked()
                {
                    self.open_recording();
                }
                if ui
                    .add_enabled(
                        self.project.is_some(),
                        eg::Button::new("Import recordings…"),
                    )
                    .on_hover_text("Copy one or more logs into the project’s run library")
                    .on_disabled_hover_text("Open a project to import recordings")
                    .clicked()
                {
                    self.import_dialog();
                }
                if ui
                    .add_enabled(self.project.is_some(), eg::Button::new("Refresh"))
                    .on_hover_text("Scan the project’s runs folder")
                    .clicked()
                {
                    self.confirm_clean_runs = false;
                    self.refresh_runs();
                }
                if !self.runs.is_empty() {
                    if self.confirm_clean_runs {
                        let p = theme::Palette::from_ui(ui);
                        if ui
                            .button(
                                eg::RichText::new(format!("Confirm clean ({})", self.runs.len()))
                                    .color(p.red),
                            )
                            .clicked()
                        {
                            self.confirm_clean_runs = false;
                            let active_capture = if self.live.active() {
                                self.live.capture_path().map(std::path::Path::to_path_buf)
                            } else {
                                None
                            };
                            let mut removed = 0usize;
                            let mut skipped = 0usize;
                            let mut errors = Vec::new();
                            for entry in self.runs.clone() {
                                if active_capture.as_deref() == Some(entry.path.as_path()) {
                                    skipped += 1;
                                    continue;
                                }
                                match std::fs::remove_file(&entry.path) {
                                    Ok(()) => {
                                        if self
                                            .recordings
                                            .loaded
                                            .as_ref()
                                            .is_some_and(|r| r.path == entry.path)
                                        {
                                            self.recordings.loaded = None;
                                            self.session = 0;
                                            self.replay.reset();
                                        }
                                        removed += 1;
                                    }
                                    Err(e) => {
                                        errors.push(format!("{}: {e}", entry.path.display()));
                                    }
                                }
                            }
                            self.refresh_runs();
                            if !errors.is_empty() {
                                self.fail(errors.join("\n"));
                            } else if skipped > 0 {
                                self.succeed(format!(
                                    "Deleted {removed} log(s); kept {skipped} active capture"
                                ));
                            } else {
                                self.succeed(format!("Deleted {removed} log(s)"));
                            }
                        }
                        if ui.small_button("Cancel").clicked() {
                            self.confirm_clean_runs = false;
                        }
                    } else if ui
                        .button("Clean logs")
                        .on_hover_text("Delete all recorded logs in the project’s runs folder")
                        .clicked()
                    {
                        self.confirm_clean_runs = true;
                    }
                }
            });
        });
        let p = theme::Palette::from_ui(ui);
        if let Some(root) = self.root().map(std::path::Path::to_path_buf) {
            let runs_dir = root.join("runs");
            let mut dir_text = runs_dir.display().to_string();
            ui.horizontal_wrapped(|ui| {
                ui.label(eg::RichText::new("Log directory:").small().color(p.dim));
                ui.add(
                    eg::TextEdit::singleline(&mut dir_text)
                        .font(eg::TextStyle::Monospace)
                        .desired_width(320.0),
                );
                if ui.small_button("Copy path").clicked() {
                    if crate::clipboard::set_text(&dir_text) {
                        self.succeed("Runs directory path copied");
                    } else {
                        self.fail("Clipboard unavailable");
                    }
                }
                if ui.small_button("Open folder").clicked() {
                    crate::clipboard::open_folder(&runs_dir);
                }
            });
        }
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Project recordings");
            if self.runs.is_empty() {
                ui.label(
                    eg::RichText::new(if self.project.is_some() {
                        "Import logs to add them to the library."
                    } else {
                        "Open a project to view its run library."
                    })
                    .color(p.dim),
                );
                return;
            }
            ui.add(eg::TextEdit::singleline(&mut self.run_filter).hint_text("Filter by filename…"));
            let filter = self.run_filter.to_lowercase();
            let active = self.recordings.loaded.as_ref().map(|run| &run.path);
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
            let row_height = ui.spacing().interact_size.y + 8.0;
            eg::ScrollArea::vertical()
                .id_salt("recording_rows")
                .max_height(600.0)
                .show_rows(ui, row_height, rows.len(), |ui, range| {
                    for (name, entry) in &rows[range] {
                        let is_live_capture = self.live.active()
                            && self.live.capture_path() == Some(entry.path.as_path());
                        ui.horizontal(|ui| {
                            let label = eg::Button::new(eg::RichText::new(name.as_ref()).strong())
                                .selected(active == Some(&entry.path))
                                .truncate()
                                .min_size(eg::vec2(
                                    (ui.available_width() - 225.0).max(90.0),
                                    row_height,
                                ));
                            if ui
                                .add_enabled(!self.recordings.busy(), label)
                                .on_hover_text(entry.path.display().to_string())
                                .clicked()
                            {
                                selected = Some(entry.path.clone());
                            }
                            if ui.small_button("Copy path").clicked() {
                                crate::clipboard::set_text(&entry.path.display().to_string());
                            }
                            if ui
                                .add_enabled(
                                    !self.recordings.busy() && !is_live_capture,
                                    eg::Button::new("Delete").small(),
                                )
                                .on_hover_text("Delete this log file from disk")
                                .on_disabled_hover_text(if is_live_capture {
                                    "Stop the active USB capture before deleting"
                                } else {
                                    "Wait for recording task to finish"
                                })
                                .clicked()
                            {
                                to_delete = Some(entry.path.clone());
                            }
                            let size = if entry.bytes < 1024 * 1024 {
                                format!("{:.1} KiB", entry.bytes as f64 / 1024.0)
                            } else {
                                format!("{:.1} MiB", entry.bytes as f64 / (1024.0 * 1024.0))
                            };
                            ui.label(eg::RichText::new(size).small().color(p.dim));
                        });
                    }
                });
            if let Some(path) = to_delete {
                self.confirm_clean_runs = false;
                match std::fs::remove_file(&path) {
                    Ok(()) => {
                        if self
                            .recordings
                            .loaded
                            .as_ref()
                            .is_some_and(|r| r.path == path)
                        {
                            self.recordings.loaded = None;
                            self.session = 0;
                            self.replay.reset();
                        }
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
    pub(crate) fn settings_ui(&mut self, ui: &mut eg::Ui, ctx: &eg::Context) {
        theme::section(
            ui,
            "Settings",
            "Set the desktop appearance and find the local agent command.",
        );
        let changed = theme::panel(ui)
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.heading("Appearance");
                let mut changed = ui.checkbox(&mut self.prefs.light, "Light theme").changed();
                let mut scale = self.prefs.ui_scale();
                if ui
                    .add(
                        eg::Slider::new(&mut scale, 0.8..=2.0)
                            .step_by(0.05)
                            .text("UI scale"),
                    )
                    .changed()
                {
                    self.prefs.scale = Some(scale);
                    changed = true;
                }
                if ui.small_button("Reset scale").clicked() {
                    self.prefs.scale = None;
                    changed = true;
                }
                ui.label("Accent color");
                ui.horizontal_wrapped(|ui| {
                    for (accent, name) in theme::Accent::ALL {
                        changed |= ui
                            .selectable_value(&mut self.prefs.accent, accent, name)
                            .changed();
                    }
                });
                ui.small(format!("Preferences · {}", prefs_path().display()));
                changed
            })
            .inner;
        if changed {
            theme::apply(ctx, self.prefs.light, self.prefs.accent);
            ctx.set_zoom_factor(self.prefs.ui_scale());
            self.persist_preferences();
        }
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Agent connection");
            ui.label(
                "The ozton-hub CLI exposes the same project and analysis tools over local MCP.",
            );
            ui.horizontal_wrapped(|ui| {
                ui.code("ozton-hub mcp");
                if ui.button("Copy command").clicked() {
                    ui.ctx().copy_text("ozton-hub mcp".into());
                    self.succeed("MCP command copied");
                }
            });
        });
    }
}
