use std::{path::Path, sync::mpsc, thread};

use eframe::egui as eg;
use ozton_sim_onshape::{ImportError, OnshapeConfig, OnshapeRef, PreparedImport};

use super::SimConfigPanel;

impl SimConfigPanel {
    pub(super) fn import_ui(&mut self, ui: &mut eg::Ui, root: &Path) {
        let busy = self.import_rx.is_some();
        let robot_yaml = ozton_robot::source_path(root);
        let hardware = robot_yaml.is_file().then_some(robot_yaml);
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                let with_model = ui.button("Import assembly & GLB…").clicked();
                let assembly_only = ui.button("Import assembly JSON…").clicked();
                let assembly = (with_model || assembly_only)
                    .then(|| {
                        rfd::FileDialog::new()
                            .add_filter("Onshape assembly", &["json"])
                            .pick_file()
                    })
                    .flatten();
                if let Some(assembly) = assembly {
                    let glb = with_model
                        .then(|| {
                            rfd::FileDialog::new()
                                .add_filter("Onshape GLB", &["glb"])
                                .pick_file()
                        })
                        .flatten();
                    if !with_model || glb.is_some() {
                        let hardware = hardware.clone();
                        self.start_import(ui, "Importing Onshape assembly…", move || {
                            PreparedImport::from_files(
                                &assembly,
                                glb.as_deref(),
                                hardware.as_deref(),
                            )
                        });
                    }
                }
                if ui.button("Reload sim_robot.json").clicked() && self.import_rx.is_none() {
                    self.status_msg = None;
                    self.reload(root);
                }
            });
            ui.horizontal(|ui| {
                ui.label("Onshape URL");
                ui.add(
                    eg::TextEdit::singleline(&mut self.onshape_url)
                        .hint_text("https://cad.onshape.com/documents/…/w/…/e/…")
                        .desired_width((ui.available_width() - 165.0).max(120.0)),
                );
                if ui
                    .add_enabled(
                        self.import_rx.is_none() && !self.onshape_url.trim().is_empty(),
                        eg::Button::new("Fetch from Onshape"),
                    )
                    .clicked()
                {
                    match OnshapeRef::parse_url(&self.onshape_url)
                        .and_then(|reference| Ok((reference, OnshapeConfig::from_env()?)))
                    {
                        Ok((reference, config)) => {
                            self.start_import(ui, "Fetching Onshape assembly…", move || {
                                PreparedImport::from_onshape(
                                    &config,
                                    &reference,
                                    hardware.as_deref(),
                                )
                            });
                        }
                        Err(error) => self.status_msg = Some((false, error.to_string())),
                    }
                }
            });
        });
        if self.import_rx.is_some() {
            ui.spinner();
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
