//! Staged firmware controls, streaming output, and transfer review.
use super::{Deployment, Operation};
use crate::{desktop_feedback, theme, Form};

impl Deployment {
    pub fn ui(&mut self, ui: &mut Form, blocked: Option<&'static str>, live_active: bool) -> bool {
        theme::section(
            ui,
            "Build & deploy",
            "Build release firmware and upload a selected artifact to a V5 Brain.",
        );
        let Some(root) = &self.root else {
            ui.panel(|ui| {
                ui.label("Open a robot project to configure and stage firmware.");
            });
            return false;
        };
        ui.label(root.display().to_string());
        if let Some(firmware) = &self.firmware {
            ui.label(format!(
                "{}  /  {}  /  thumbv7a-vex-v5",
                firmware.package, firmware.binary
            ));
        }
        let mut build = false;
        ui.enabled(!self.busy(), |ui| {
            ui.panel(|ui| {
                ui.heading("Firmware profile");
                ui.row(|ui| {
                    ui.enabled(
                        self.firmware.as_ref().is_some_and(|f| f.logging_available),
                        |ui| ui.toggle(&mut self.logging, "Enable logging"),
                    );
                    ui.toggle(&mut self.nix, "Use project Nix shell");
                });
                build = ui.enabled(blocked.is_none(), |ui| ui.primary("Build release"));
            });
            ui.panel(|ui| {
                ui.row(|ui| {
                    ui.heading("Staged builds");
                    if ui.button("Refresh") {
                        self.confirm_clean = false;
                        self.refresh();
                    }
                    if let Some(id) = self.selected.clone() {
                        if ui.button("Delete selected") {
                            self.confirm_clean = false;
                            if let Some(root) = self.root.clone() {
                                match ozton_analysis::deploy::delete_artifact(&root, &id) {
                                    Ok(()) => {
                                        self.status = format!("Deleted build {id}");
                                        self.refresh();
                                    }
                                    Err(e) => self.status = e,
                                }
                            }
                        }
                    }
                    if !self.artifacts.is_empty() {
                        if self.confirm_clean {
                            if ui.button(format!("Confirm clean ({})", self.artifacts.len())) {
                                self.confirm_clean = false;
                                if let Some(root) = self.root.clone() {
                                    match ozton_analysis::deploy::clean_artifacts(&root) {
                                        Ok(n) => {
                                            self.status = format!("Cleaned {n} staged build(s)");
                                            self.refresh();
                                        }
                                        Err(e) => self.status = e,
                                    }
                                }
                            }
                            if ui.button("Cancel") {
                                self.confirm_clean = false;
                            }
                        } else if ui.button("Clean all") {
                            self.confirm_clean = true;
                        }
                    }
                });
                if self.artifacts.is_empty() {
                    ui.label("Build release firmware to create a staged artifact.");
                }
                ui.stack(|ui| {
                    for a in &self.artifacts {
                        let hash = a.sha256.get(..12).unwrap_or(&a.sha256);
                        let profile = if a.logging { "Logging" } else { "Competition" };
                        ui.choice(
                            &mut self.selected,
                            Some(a.id.clone()),
                            format!(
                                "{}  ·  {profile}  ·  {:.1} KiB  ·  {hash}",
                                a.id,
                                a.bytes as f64 / 1024.0
                            ),
                        );
                    }
                });
                ui.separator();
                ui.row(|ui| {
                    ui.label("Brain slot");
                    ui.number(&mut self.slot, Some(1..=8), "");
                    ui.toggle(&mut self.cold, "Refresh differential base");
                    let upload = ui.enabled(self.selected.is_some() && !live_active, |ui| {
                        ui.primary("Upload now")
                    });
                    if upload {
                        self.launch(Operation::Upload);
                    }
                    if ui.enabled_action(!live_active, "Run slot") {
                        self.status = match ozton_analysis::deploy::run_slot(self.slot) {
                            Ok(port) => format!("Started slot {} via {port}", self.slot),
                            Err(e) => e,
                        };
                    }
                    if ui.enabled_action(!live_active, "Stop slot") {
                        self.status = match ozton_analysis::deploy::stop_slot(self.slot) {
                            Ok(port) => format!("Stopped slot {} via {port}", self.slot),
                            Err(e) => e,
                        };
                    }
                });
            });
        });
        if self.busy() {
            ui.row(|ui| {
                ui.label(self.stage_label());
                desktop_feedback::progress(ui, 240.0, self.fraction());
                if ui.button("Cancel") {
                    self.cancel();
                }
            });
        }
        ui.label(if self.status.is_empty() {
            "Waiting for a build or transfer"
        } else {
            &self.status
        });
        ui.weak("Full output is in the global Terminal panel.");
        build
    }
}
