//! Onshape-URL-only import controls and provenance summary.

use std::{path::Path, sync::mpsc, thread};

use ozton_onshape_import::{ImportError, PreparedImport};
use ozton_workspace::onshape::{self, OnshapeRef};

use super::SimConfigPanel;
use crate::{
    shell::commands::Command,
    theme::{self, Palette},
    Form,
};

#[derive(Clone, Copy)]
pub(crate) enum ImportCommand {
    Fetch,
    Reload,
}

impl SimConfigPanel {
    pub(in crate::workspaces::robot) fn cad_import_ui(&mut self, ui: &mut Form, root: &Path) {
        self.ensure_loaded(root);
        let p = ui.p;
        let expanded = self.bundle.is_none()
            || self.importing()
            || self.status_msg.as_ref().is_some_and(|(ok, _)| !*ok);
        ui.section("Onshape assembly", expanded, |ui| {
            if let Some((ok, msg)) = &self.status_msg {
                ui.colored_label(if *ok { p.green } else { p.red }, msg);
            }
            self.import_ui(ui);
            self.report_ui(ui, p);
        });
    }

    pub(crate) fn import_enabled(&self, command: ImportCommand) -> bool {
        self.import_rx.is_none()
            && match command {
                ImportCommand::Fetch => !self.dirty && !self.onshape_url.trim().is_empty(),
                ImportCommand::Reload => true,
            }
    }

    fn import_ui(&mut self, ui: &mut Form) {
        let busy = self.import_rx.is_some();
        ui.enabled(!busy, |ui| {
            ui.row(|ui| {
                ui.label("Onshape URL");
                ui.text(
                    &mut self.onshape_url,
                    "https://cad.onshape.com/documents/…/w/…/e/…",
                );
                ui.command_button(
                    self.import_enabled(ImportCommand::Fetch),
                    false,
                    "Fetch from Onshape",
                    Command::ImportModel(ImportCommand::Fetch),
                );
                ui.command_button(
                    !busy,
                    false,
                    if self.dirty {
                        "Discard model edits"
                    } else {
                        "Reload model"
                    },
                    Command::ImportModel(ImportCommand::Reload),
                );
            });
        });
        if busy {
            ui.label("Fetching Onshape assembly, mass properties, and GLB…");
            crate::app::feedback::progress(ui, 0., None);
        }
    }

    fn report_ui(&self, ui: &mut Form, p: Palette) {
        if let Some(bundle) = &self.bundle {
            let m = &bundle.manifest;
            let sha_short = &m.meshes_sha256[..m.meshes_sha256.len().min(12)];
            let mv_short = &m.onshape.microversion[..m.onshape.microversion.len().min(12)];
            ui.label(format!(
                "{} · doc {} · mv {} · {:.1} MiB GLB ({})",
                m.name,
                &m.onshape.document_id[..m.onshape.document_id.len().min(10)],
                mv_short,
                m.meshes_bytes as f64 / (1024.0 * 1024.0),
                sha_short
            ));
        }

        if let Some(rep) = &self.last_report {
            theme::eyebrow(ui, "LAST IMPORT REPORT");
            ui.table("onshape_import_report", |ui| {
                ui.label("Assembly");
                ui.strong(&rep.robot_name);
                ui.end_row();
                ui.label("Structure");
                ui.monospace(format!(
                    "{} parts · {} bodies · {} revolutes · {} gear relations",
                    rep.total_occurrences,
                    rep.rigid_bodies,
                    rep.revolute_joints,
                    rep.gear_relations
                ));
                ui.end_row();
                ui.label("Hardware");
                ui.monospace(format!(
                    "{}/{} auto motors · {} wheels · {} sensors",
                    rep.auto_assigned_motors,
                    rep.recognized_motors,
                    rep.recognized_wheels,
                    rep.recognized_sensors
                ));
                ui.end_row();
                ui.label("Brain / Battery");
                ui.monospace(format!(
                    "Brain: {} · Battery: {}",
                    if rep.has_cad_brain {
                        "CAD"
                    } else {
                        "Mock needed"
                    },
                    if rep.has_cad_battery {
                        "CAD"
                    } else {
                        "Mock needed"
                    }
                ));
                ui.end_row();
            });
            for w in &rep.warnings {
                ui.colored_label(p.yellow, format!("⚠ {w}"));
            }
        }
    }

    pub(crate) fn dispatch_import(
        &mut self,
        command: ImportCommand,
        root: &Path,
        feedback: &mut crate::app::feedback::Feedback,
    ) {
        if !self.import_enabled(command) {
            return;
        }
        match command {
            ImportCommand::Fetch => {
                let project_root = root.to_path_buf();
                match OnshapeRef::parse_url(&self.onshape_url)
                    .and_then(|reference| Ok((reference, onshape::load_config()?)))
                {
                    Ok((reference, config)) => {
                        let status = "Fetching Onshape assembly…";
                        feedback.info(status.into());
                        self.start_import(status, move || {
                            onshape::prepare_import(&config, &reference, &project_root)
                        });
                    }
                    Err(error) => {
                        let msg = error.to_string();
                        feedback.error(msg.clone());
                        self.status_msg = Some((false, msg));
                    }
                }
            }
            ImportCommand::Reload => {
                self.status_msg = None;
                self.reload(root);
                feedback.info("Reloaded robot model".into());
            }
        }
    }

    fn start_import(
        &mut self,
        status: &str,
        prepare: impl FnOnce() -> Result<PreparedImport, ImportError> + Send + 'static,
    ) {
        let (tx, rx) = mpsc::channel();
        self.import_rx = Some(rx);
        self.status_msg = Some((true, status.into()));
        self.last_report = None;
        thread::spawn(move || {
            let _ = tx.send(prepare().map_err(Into::into));
        });
    }
}
