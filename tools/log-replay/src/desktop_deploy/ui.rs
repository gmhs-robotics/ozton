//! Staged firmware controls, streaming output, and transfer review.
use egui_macroquad::egui as eg;

use super::{Deployment, Operation};
use crate::{desktop_feedback, theme};

impl Deployment {
    pub fn ui(&mut self, ui: &mut eg::Ui, blocked: Option<&'static str>, live_active: bool) -> bool {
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
                        self.refresh();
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
                    if ui
                        .add_enabled(
                            self.selected.is_some() && !live_active,
                            eg::Button::new("Upload selected build"),
                        )
                        .on_disabled_hover_text(if live_active { "Disconnect Live Robot before uploading firmware" } else { "Select a staged build" })
                        .on_hover_text("Review the artifact and destination slot before transfer")
                        .clicked()
                    {
                        self.confirm = true;
                    }
                });
            });
        });
        self.console_ui(ui);
        build
    }

    fn console_ui(&self, ui: &mut eg::Ui) {
        let p = theme::Palette::from_ui(ui);
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.heading("Output");
                if !self.console.is_empty() && ui.small_button("Copy").clicked() {
                    ui.ctx().copy_text(self.console.join("\n"));
                }
            });
            ui.label(
                eg::RichText::new(if self.status.is_empty() {
                    "Waiting for a build or transfer"
                } else {
                    &self.status
                })
                .color(p.dim),
            );
            if self.busy() {
                desktop_feedback::progress(ui, 170.0, None);
            }
            eg::ScrollArea::both()
                .id_salt("deploy_console")
                .max_height(294.0)
                .stick_to_bottom(true)
                .show_rows(
                    ui,
                    ui.text_style_height(&eg::TextStyle::Monospace),
                    self.console.len(),
                    |ui, rows| {
                        for line in &self.console[rows] {
                            ui.add(eg::Label::new(eg::RichText::new(line).monospace()).extend());
                        }
                    },
                );
        });
    }

    pub fn confirm_ui(&mut self, ctx: &eg::Context) {
        if !self.confirm {
            return;
        }
        let modal = eg::Modal::new(eg::Id::new("confirm_firmware_upload")).show(ctx, |ui| {
            ui.set_width(440.0);
            ui.heading("Confirm firmware upload");
            ui.label(format!(
                "Overwrite Brain slot {} with this staged build?",
                self.slot
            ));
            ui.monospace(self.selected.as_deref().unwrap_or_default());
            ui.label("Connect one V5 Brain or Controller and keep the robot disabled.");
            ui.horizontal(|ui| {
                if ui.button("Cancel").clicked() {
                    return Some(false);
                }
                theme::primary(ui, "Upload now").clicked().then_some(true)
            })
            .inner
        });
        if let Some(upload) = modal.inner {
            self.confirm = false;
            if upload {
                self.launch(Operation::Upload);
            }
        } else if modal.should_close() {
            self.confirm = false;
        }
    }
}
