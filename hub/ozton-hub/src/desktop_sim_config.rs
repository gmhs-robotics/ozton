//! Onshape import, robot model configuration, and live physics parameters.

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_sim_core::{RobotCadBundle, SimRobotSpec};
use ozton_sim_onshape::{ImportReport, PreparedImport};

use crate::Form;

mod assignments;
mod cables;
mod device_bindings;
mod imports;
mod origins;
mod physics_ui;
mod rubber_bands;

use crate::{desktop_journal, theme};

#[derive(Default)]
pub struct SimConfigPanel {
    loaded_root: Option<PathBuf>,
    revision: u64,
    bundle: Option<RobotCadBundle>,
    spec: Option<SimRobotSpec>,
    compile_error: Option<String>,
    saved_bundle: Option<RobotCadBundle>,
    onshape_url: String,
    import_rx: Option<mpsc::Receiver<Result<PreparedImport, String>>>,
    last_report: Option<ImportReport>,
    status_msg: Option<(bool, String)>,
    dirty: bool,
    band_editor: rubber_bands::Editor,
    cable_editor: cables::Editor,
}

impl SimConfigPanel {
    pub fn has_changes(&self) -> bool {
        self.dirty
    }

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
        self.cable_editor = cables::Editor::default();
        self.loaded_root = Some(root.to_path_buf());
        match RobotCadBundle::load_from_project(root) {
            Ok(bundle) => {
                if self.onshape_url.trim().is_empty() {
                    self.onshape_url.clone_from(&bundle.manifest.onshape.url);
                }
                self.recompile(&bundle);
                self.saved_bundle = Some(bundle.clone());
                self.bundle = Some(bundle);
            }
            Err(error) => {
                self.saved_bundle = None;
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
        match bundle.compile() {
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

    pub fn poll(&mut self, root: &Path) -> Option<Option<SimRobotSpec>> {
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
                self.cable_editor = cables::Editor::default();
                for warning in &result.report.warnings {
                    desktop_journal::event("WARN", "cad_import", warning);
                }
                let message = format!(
                    "Saved Onshape bundle to {}",
                    result.bundle.bundle_dir.display()
                );
                desktop_journal::event("INFO", "cad_import", &message);
                self.onshape_url
                    .clone_from(&result.bundle.manifest.onshape.url);
                self.recompile(&result.bundle);
                self.saved_bundle = Some(result.bundle.clone());
                self.bundle = Some(result.bundle);
                self.last_report = Some(result.report);
                self.status_msg = Some((true, message));
                Some(self.spec.clone())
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
        ui: &mut Form,
        root: &Path,
        sim_running: bool,
    ) -> Option<(Option<SimRobotSpec>, bool)> {
        self.ensure_loaded(root);
        let mut updated: Option<(Option<SimRobotSpec>, bool)> = None;
        let p = ui.p;

        ui.separator();
        ui.panel(|ui| {
            ui.heading("Simulation & Onshape CAD");
            ui.label(if self.bundle.is_some() {
                "Robot model and mesh assets in cad/robot.ozcad/."
            } else {
                "Import an Onshape assembly URL to create cad/robot.ozcad/."
            });

            if let Some((ok, msg)) = &self.status_msg {
                ui.colored_label(if *ok { p.green } else { p.red }, msg);
            }

            theme::eyebrow(ui, "ONSHAPE IMPORT");
            self.import_ui(ui, root);
            self.report_ui(ui, p);

            if self.import_rx.is_some() {
                return;
            }
            if let Some(bundle) = &mut self.bundle {
                ui.separator();
                if let Some(err) = &self.compile_error {
                    ui.colored_label(p.yellow, format!("Bundle validation: {err}"));
                }
                let mut edited = false;
                edited |= device_bindings::show(ui, bundle, p);
                edited |= origins::show(ui, bundle, p);
                edited |= assignments::show(ui, bundle, p);
                edited |= self.band_editor.show(ui, bundle, p);
                edited |= self.cable_editor.show(ui, bundle, self.spec.as_ref());
                edited |= physics_ui::show(ui, bundle);
                if edited {
                    self.dirty = true;
                }

                let mut save_clicked = false;
                let mut push_clicked = false;
                ui.row(|ui| {
                    let label = if self.dirty {
                        "Save Robot Model *"
                    } else {
                        "Save Robot Model"
                    };
                    if ui.enabled(self.import_rx.is_none(), |ui| ui.primary(label)) {
                        save_clicked = true;
                    }
                    if ui.enabled_action(
                        sim_running && self.spec.is_some(),
                        "Apply Params to Running Sims",
                    ) {
                        push_clicked = true;
                    }
                });

                if save_clicked {
                    updated = self.save_model(root, sim_running);
                } else if push_clicked {
                    if let Some(spec) = &self.spec {
                        updated = Some((Some(spec.clone()), true));
                        self.status_msg =
                            Some((true, "Sent parameters to running simulations".into()));
                    }
                }
            }
        });

        updated
    }

    fn save_model(&mut self, root: &Path, sim_running: bool) -> Option<(Option<SimRobotSpec>, bool)> {
        let bundle = self.bundle.clone()?;
        let saved = RobotCadBundle::load_from_dir(&bundle.bundle_dir, Some(root)).and_then(|disk| {
            if Some(&disk) != self.saved_bundle.as_ref() {
                return Err(ozton_sim_core::SpecError::Validation(
                    "Robot model changed elsewhere; reload before saving".into(),
                ));
            }
            bundle.save()
        });
        match saved {
            Ok(()) => {
                self.saved_bundle = Some(bundle.clone());
                self.revision += 1;
                self.dirty = false;
                self.recompile(&bundle);
                self.status_msg = Some((true, "Saved robot model".into()));
                Some((self.spec.clone(), sim_running))
            }
            Err(error) => {
                self.status_msg = Some((false, format!("Save failed: {error}")));
                None
            }
        }
    }
}

/// Shorten deeply-nested Onshape assembly paths for compact sidebar tables while callers
/// attach the full verbatim path via ``.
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
        && (segs.last().is_some_and(|s| {
            s.contains("(276-") || s.contains("(275-") || s.eq_ignore_ascii_case("wheel + gear <1>")
        }))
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
