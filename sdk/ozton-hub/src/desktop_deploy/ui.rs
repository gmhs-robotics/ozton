//! Staged firmware controls, streaming output, and transfer review.
use egui_macroquad::egui as eg;

use super::{Deployment, Operation};
use crate::{desktop_feedback, theme};

impl Deployment {
    pub fn ui(
        &mut self,
        ui: &mut eg::Ui,
        blocked: Option<&'static str>,
        live_active: bool,
    ) -> bool {
        theme::section(
            ui,
            "Build & deploy",
            "Build release firmware and upload a selected artifact to a V5 Brain.",
        );
        let Some(root) = &self.root else {
            theme::panel(ui).show(ui, |ui| {
                ui.label("Open a robot project to configure and stage firmware.");
            });
            return false;
        };
        ui.add(
            eg::Label::new(eg::RichText::new(root.display().to_string()).monospace()).truncate(),
        );
        if let Some(firmware) = &self.firmware {
            ui.label(format!(
                "{}  /  {}  /  thumbv7a-vex-v5",
                firmware.package, firmware.binary
            ));
        }
        let mut build = false;
        ui.add_enabled_ui(!self.busy(), |ui| {
            theme::panel(ui).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.heading("Firmware profile");
                ui.horizontal_wrapped(|ui| {
                    ui.add_enabled(
                        self.firmware.as_ref().is_some_and(|f| f.logging_available),
                        eg::Checkbox::new(&mut self.logging, "Enable logging"),
                    )
                    .on_hover_text("Enable USB diagnostics and SD logging in the staged firmware");
                    ui.checkbox(&mut self.nix, "Use project Nix shell")
                        .on_hover_text("Build with the toolchain specified by the project flake");
                });
                build = ui
                    .add_enabled_ui(blocked.is_none(), |ui| theme::primary(ui, "Build release"))
                    .inner
                    .on_disabled_hover_text(blocked.unwrap_or_default())
                    .on_hover_text("Compile and stage release firmware")
                    .clicked();
            });
            theme::panel(ui).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.heading("Staged builds");
                    if ui
                        .button("Refresh")
                        .on_hover_text("Scan the local artifact cache")
                        .clicked()
                    {
                        self.confirm_clean = false;
                        self.refresh();
                    }
                    if let Some(id) = self.selected.clone() {
                        if ui
                            .button("Delete selected")
                            .on_hover_text("Remove the selected staged build from disk")
                            .clicked()
                        {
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
                            if ui
                                .button(
                                    eg::RichText::new(format!(
                                        "Confirm clean ({})",
                                        self.artifacts.len()
                                    ))
                                    .color(theme::Palette::from_ui(ui).red),
                                )
                                .clicked()
                            {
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
                            if ui.small_button("Cancel").clicked() {
                                self.confirm_clean = false;
                            }
                        } else if ui
                            .button("Clean all")
                            .on_hover_text("Delete all staged builds in .ozton/builds")
                            .clicked()
                        {
                            self.confirm_clean = true;
                        }
                    }
                });
                if self.artifacts.is_empty() {
                    ui.label("Build release firmware to create a staged artifact.");
                }
                eg::ScrollArea::vertical()
                    .id_salt("builds")
                    .max_height(145.0)
                    .show(ui, |ui| {
                        for a in &self.artifacts {
                            let hash = a.sha256.get(..12).unwrap_or(&a.sha256);
                            let profile = if a.logging { "Logging" } else { "Competition" };
                            ui.selectable_value(
                                &mut self.selected,
                                Some(a.id.clone()),
                                format!(
                                    "{}  ·  {profile}  ·  {:.1} KiB  ·  {hash}",
                                    a.id,
                                    a.bytes as f64 / 1024.0
                                ),
                            )
                            .on_hover_text(format!(
                                "SHA-256 {}\nSource {:?}\nOzton {:?}",
                                a.sha256, a.source_revision, a.ozton_revision
                            ));
                        }
                    });
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    ui.label("Brain slot");
                    ui.add(eg::DragValue::new(&mut self.slot).range(1..=8));
                    ui.checkbox(&mut self.cold, "Refresh differential base");
                    let upload = ui
                        .add_enabled_ui(self.selected.is_some() && !live_active, |ui| {
                            theme::primary(ui, "Upload now")
                        })
                        .inner;
                    if upload
                        .on_disabled_hover_text(if live_active { "Disconnect Live Robot before uploading firmware" } else { "Select a staged build" })
                        .on_hover_text("Immediately upload this staged build to the selected Brain slot over native USB/controller CDC2.")
                        .clicked()
                    {
                        self.launch(Operation::Upload);
                    }
                    if ui
                        .add_enabled(!live_active, eg::Button::new("Run slot"))
                        .on_hover_text("Start the program currently in the selected slot")
                        .clicked()
                    {
                        self.status = match ozton_analysis::deploy::run_slot(self.slot) {
                            Ok(port) => format!("Started slot {} via {port}", self.slot),
                            Err(e) => e,
                        };
                    }
                    if ui
                        .add_enabled(!live_active, eg::Button::new("Stop slot"))
                        .on_hover_text("Stop the program currently running in the selected slot")
                        .clicked()
                    {
                        self.status = match ozton_analysis::deploy::stop_slot(self.slot) {
                            Ok(port) => format!("Stopped slot {} via {port}", self.slot),
                            Err(e) => e,
                        };
                    }
                });
            });
        });
        if self.busy() {
            ui.horizontal(|ui| {
                ui.label(self.stage_label());
                desktop_feedback::progress(ui, 240.0, self.fraction());
                if ui.button("Cancel").clicked() {
                    self.cancel();
                }
            });
        }
        ui.label(if self.status.is_empty() {
            "Waiting for a build or transfer"
        } else {
            &self.status
        });
        ui.small("Full output is in the global Terminal panel.");
        build
    }
}
