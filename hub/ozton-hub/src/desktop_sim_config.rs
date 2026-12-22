//! Onshape CAD bundle configuration, manual overrides (`cad/robot.ozcad/overrides.json`),
//! and live `PhysicsParams` editor.

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use eframe::egui as eg;
use ozton_sim_core::{RobotCadBundle, SimRobotSpec};
use ozton_sim_onshape::{ImportReport, PreparedImport};

mod assignments;
mod device_bindings;
mod imports;
mod origins;
mod physics_ui;
mod rubber_bands;

use crate::{desktop_journal, theme, theme::Palette};

#[derive(Default)]
pub struct SimConfigPanel {
    loaded_root: Option<PathBuf>,
    revision: u64,
    bundle: Option<RobotCadBundle>,
    spec: Option<SimRobotSpec>,
    compile_error: Option<String>,
    hardware: Option<ozton_robot::Robot>,
    onshape_url: String,
    import_rx: Option<mpsc::Receiver<Result<PreparedImport, String>>>,
    last_report: Option<ImportReport>,
    status_msg: Option<(bool, String)>,
    dirty: bool,
    band_editor: rubber_bands::Editor,
}

impl SimConfigPanel {
    pub fn ensure_loaded(&mut self, root: &Path) {
        if self.loaded_root.as_deref() == Some(root) {
            return;
        }
        self.reload(root);
    }

    pub fn robot_spec(&mut self, root: &Path) -> (Option<&SimRobotSpec>, u64) {
        self.ensure_loaded(root);
        (self.spec.as_ref(), self.revision)
    }

    pub fn reload(&mut self, root: &Path) {
        if self.import_rx.take().is_some() {
            self.status_msg = Some((
                false,
                "Onshape import canceled because project configuration reloaded".into(),
            ));
        }
        self.revision += 1;
        self.dirty = false;
        self.band_editor = rubber_bands::Editor::default();
        self.loaded_root = Some(root.to_path_buf());
        self.hardware = ozton_robot::Robot::read(&ozton_robot::source_path(root)).ok();
        match RobotCadBundle::load_from_project(root) {
            Ok(bundle) => {
                if self.onshape_url.trim().is_empty() {
                    self.onshape_url.clone_from(&bundle.manifest.onshape.url);
                }
                self.recompile(&bundle);
                self.bundle = Some(bundle);
            }
            Err(error) => {
                self.bundle = None;
                self.spec = None;
                self.compile_error = None;
                self.status_msg = Some((
                    false,
                    format!("No Onshape CAD bundle loaded ({error}); import an Onshape URL below."),
                ));
            }
        }
    }

    fn recompile(&mut self, bundle: &RobotCadBundle) {
        match bundle.compile(self.hardware.as_ref()) {
            Ok(spec) => {
                self.spec = Some(spec);
                self.compile_error = None;
            }
            Err(error) => {
                self.spec = None;
                self.compile_error = Some(error.to_string());
            }
        }
    }

    pub fn poll(&mut self, root: &Path) -> Option<SimRobotSpec> {
        if self.loaded_root.as_deref() != Some(root) {
            self.import_rx = None;
            return None;
        }
        let result = self.import_rx.as_ref()?.try_recv();
        let prepared = match result {
            Err(mpsc::TryRecvError::Empty) => return None,
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("Onshape CAD import stopped unexpectedly".into())
            }
            Ok(prepared) => prepared,
        };
        self.import_rx = None;
        match prepared.and_then(|import| import.save().map_err(|error| error.to_string())) {
            Ok(result) => {
                self.revision += 1;
                self.dirty = false;
                self.band_editor = rubber_bands::Editor::default();
                for warning in &result.report.warnings {
                    desktop_journal::event("WARN", "cad_import", warning);
                }
                let message = format!("Saved Onshape bundle to {}", result.bundle.bundle_dir.display());
                desktop_journal::event("INFO", "cad_import", &message);
                self.onshape_url
                    .clone_from(&result.bundle.manifest.onshape.url);
                self.recompile(&result.bundle);
                self.bundle = Some(result.bundle);
                self.last_report = Some(result.report);
                self.status_msg = Some((true, message));
                self.spec.clone()
            }
            Err(error) => {
                let message = format!("Onshape import failed. {error}");
                desktop_journal::event("ERROR", "cad_import", &message);
                self.status_msg = Some((false, message));
                None
            }
        }
    }

    /// Render "Simulation & Onshape CAD" configuration and manual overrides.
    /// Returns `Some((spec, hot_push))` when overrides were saved or pushed to running sims.
    pub fn ui(
        &mut self,
        ui: &mut eg::Ui,
        root: &Path,
        sim_running: bool,
    ) -> Option<(SimRobotSpec, bool)> {
        self.ensure_loaded(root);
        let mut updated: Option<(SimRobotSpec, bool)> = None;
        let p = Palette::from_ui(ui);

        ui.separator();
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Simulation & Onshape CAD");
            ui.label(
                eg::RichText::new(if self.bundle.is_some() {
                    "Canonical Onshape CAD bundle (cad/robot.ozcad/) with persisted manual overrides."
                } else {
                    "Import an Onshape assembly URL to create cad/robot.ozcad/."
                })
                .small()
                .color(p.dim),
            );

            if let Some((ok, msg)) = &self.status_msg {
                ui.colored_label(if *ok { p.green } else { p.red }, msg);
            }

            ui.add_space(4.0);
            theme::eyebrow(ui, "ONSHAPE IMPORT");
            self.import_ui(ui, root);
            self.report_ui(ui, p);

            if let Some(bundle) = &mut self.bundle {
                ui.separator();
                if let Some(err) = &self.compile_error {
                    ui.colored_label(p.yellow, format!("Bundle validation: {err}"));
                }
                let mut edited = false;
                edited |= device_bindings::show(ui, bundle, self.hardware.as_ref(), p);
                edited |= origins::show(ui, bundle, p);
                edited |= assignments::show(ui, bundle, p);
                edited |= self.band_editor.show(ui, bundle, p);
                edited |= physics_ui::show(ui, bundle);
                if edited {
                    self.dirty = true;
                }

                ui.add_space(6.0);
                let mut save_clicked = false;
                let mut push_clicked = false;
                ui.horizontal_wrapped(|ui| {
                    let label = if self.dirty {
                        "Save Overrides *"
                    } else {
                        "Save Overrides"
                    };
                    if ui
                        .add_enabled_ui(self.import_rx.is_none(), |ui| theme::primary(ui, label))
                        .inner
                        .clicked()
                    {
                        save_clicked = true;
                    }
                    if ui
                        .add_enabled(
                            sim_running && self.spec.is_some(),
                            eg::Button::new("Apply Params to Running Sims"),
                        )
                        .on_hover_text("Send active physics parameters to running simulations")
                        .clicked()
                    {
                        push_clicked = true;
                    }
                });

                if save_clicked {
                    updated = self.save_overrides(sim_running);
                } else if push_clicked {
                    if let Some(spec) = &self.spec {
                        updated = Some((spec.clone(), true));
                        self.status_msg = Some((true, "Sent parameters to running simulations".into()));
                    }
                }
            }
        });

        updated
    }

    fn save_overrides(&mut self, sim_running: bool) -> Option<(SimRobotSpec, bool)> {
        let bundle = self.bundle.clone()?;
        match bundle.save_overrides() {
            Ok(()) => {
                self.revision += 1;
                self.dirty = false;
                self.recompile(&bundle);
                if let Some(spec) = &self.spec {
                    self.status_msg = Some((
                        true,
                        format!(
                            "Saved overrides to {}",
                            bundle.bundle_dir.join("overrides.json").display()
                        ),
                    ));
                    return Some((spec.clone(), sim_running));
                }
                self.status_msg = Some((
                    true,
                    "Saved overrides.json (resolve remaining validation warning above before simulating)"
                        .into(),
                ));
                None
            }
            Err(error) => {
                self.status_msg = Some((false, format!("Save failed: {error}")));
                None
            }
        }
    }
}

/// Shorten deeply-nested Onshape assembly paths for compact sidebar tables while callers
/// attach the full verbatim path via `.on_hover_text(...)`.
pub(super) fn compact_cad_label(raw: &str) -> String {
    let (path_part, mate_suffix) = match raw.split_once(" :: ") {
        Some((p, m)) => (p, Some(m)),
        None => (raw, None),
    };
    let mut segs: Vec<&str> = path_part
        .split(" / ")
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .collect();
    // Drop generic outer root wrapper and verbose leaf VEX SKU names when a descriptive parent exists.
    if segs.len() > 2 && segs[0].to_ascii_lowercase().starts_with("chassis") {
        segs.remove(0);
    }
    while segs.len() > 2
        && (segs.last().is_some_and(|s| s.contains("(276-") || s.contains("(275-") || s.eq_ignore_ascii_case("wheel + gear <1>")))
    {
        segs.pop();
    }
    let head = if segs.len() > 2 {
        segs[segs.len() - 2..].join(" / ")
    } else {
        segs.join(" / ")
    };
    let full = match mate_suffix {
        Some(m) => format!("{head} · {m}"),
        None => head,
    };
    if full.chars().count() > 34 {
        let mut s: String = full.chars().take(33).collect();
        s.push('…');
        s
    } else {
        full
    }
}
