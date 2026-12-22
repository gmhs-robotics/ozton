//! Onshape-URL-only import controls and provenance summary.

use std::{path::Path, sync::mpsc, thread};

use eframe::egui as eg;
use ozton_sim_onshape::{ImportError, OnshapeConfig, OnshapeRef, PreparedImport};

use super::SimConfigPanel;
use crate::theme::{self, Palette};

impl SimConfigPanel {
    pub(super) fn import_ui(&mut self, ui: &mut eg::Ui, root: &Path) {
        let busy = self.import_rx.is_some();
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal(|ui| {
                ui.label("Onshape URL");
                ui.add(
                    eg::TextEdit::singleline(&mut self.onshape_url)
                        .hint_text("https://cad.onshape.com/documents/…/w/…/e/…")
                        .desired_width((ui.available_width() - 255.0).max(120.0)),
                );
                if ui
                    .add_enabled(
                        !busy && !self.onshape_url.trim().is_empty(),
                        eg::Button::new("Fetch from Onshape"),
                    )
                    .clicked()
                {
                    let project_root = root.to_path_buf();
                    match OnshapeRef::parse_url(&self.onshape_url)
                        .and_then(|reference| Ok((reference, OnshapeConfig::load()?)))
                    {
                        Ok((reference, config)) => {
                            self.start_import(ui, "Fetching Onshape assembly…", move || {
                                PreparedImport::from_onshape(&config, &reference, &project_root)
                            });
                        }
                        Err(error) => self.status_msg = Some((false, error.to_string())),
                    }
                }
                if ui.button("Reload bundle").clicked() && !busy {
                    self.status_msg = None;
                    self.reload(root);
                }
            });
        });
        if busy {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Fetching Onshape assembly, mass properties, and GLB…");
            });
        }
    }

    pub(super) fn report_ui(&self, ui: &mut eg::Ui, p: Palette) {
        if let Some(bundle) = &self.bundle {
            let m = &bundle.manifest;
            let sha_short = &m.meshes_sha256[..m.meshes_sha256.len().min(12)];
            let mv_short = &m.onshape.microversion[..m.onshape.microversion.len().min(12)];
            ui.label(
                eg::RichText::new(format!(
                    "{} · doc {} · mv {} · {:.1} MiB GLB ({})",
                    m.name,
                    &m.onshape.document_id[..m.onshape.document_id.len().min(10)],
                    mv_short,
                    m.meshes_bytes as f64 / (1024.0 * 1024.0),
                    sha_short
                ))
                .small()
                .monospace()
                .color(p.dim),
            );
        }

        if let Some(rep) = &self.last_report {
            ui.add_space(4.0);
            theme::eyebrow(ui, "LAST IMPORT REPORT");
            eg::Grid::new("onshape_import_report")
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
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
                        if rep.has_cad_brain { "CAD" } else { "Mock needed" },
                        if rep.has_cad_battery { "CAD" } else { "Mock needed" }
                    ));
                    ui.end_row();
                });
            for w in &rep.warnings {
                ui.colored_label(p.yellow, format!("⚠ {w}"));
            }
        }
    }

    fn start_import(
        &mut self,
        ui: &eg::Ui,
        status: &str,
        prepare: impl FnOnce() -> Result<PreparedImport, ImportError> + Send + 'static,
    ) {
        let (tx, rx) = mpsc::channel();
        self.import_rx = Some(rx);
        self.status_msg = Some((true, status.into()));
        self.last_report = None;
        let context = ui.ctx().clone();
        thread::spawn(move || {
            let _ = tx.send(prepare().map_err(|error| error.to_string()));
            context.request_repaint();
        });
    }
}
