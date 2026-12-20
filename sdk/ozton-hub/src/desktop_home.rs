//! Project launcher (shown only when no project is open) and shared 3D field viewport.
use eg::RichText;
use egui_macroquad::egui as eg;

use crate::{
    theme::{self, Palette},
    App,
};

impl App {
    pub(crate) fn launcher(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default()
            .frame(eg::Frame::NONE.inner_margin(eg::Margin::same(32)))
            .show(ctx, |ui| {
                let p = Palette::from_ui_context(ctx);
                let card_w = 520.0_f32.min(ui.available_width()).max(280.0);
                ui.vertical_centered(|ui| {
                    ui.add_space((ui.available_height() * 0.14).max(16.0));
                    ui.allocate_ui_with_layout(
                        eg::vec2(card_w, 0.0),
                        eg::Layout::top_down(eg::Align::Min),
                        |ui| {
                            ui.label(RichText::new("OZTON HUB").size(34.0).strong());
                            ui.label(
                                RichText::new("Open a VEX V5 robot project to launch the IDE.")
                                    .color(p.dim),
                            );
                            ui.add_space(16.0);
                            ui.horizontal(|ui| {
                                if theme::primary(ui, "Open Project…")
                                    .on_hover_text(
                                        "Choose a Rust application folder containing Cargo.toml",
                                    )
                                    .clicked()
                                {
                                    self.pick_project();
                                }
                                if ui
                                    .button("New Project…")
                                    .on_hover_text(
                                        "Initialize Ozton project metadata in a Rust folder",
                                    )
                                    .clicked()
                                {
                                    self.new_project();
                                }
                            });
                            ui.add_space(18.0);
                            theme::panel(ui).show(ui, |ui| {
                                ui.set_min_width(ui.available_width());
                                ui.heading("Recent Projects");
                                if self.prefs.recent.is_empty() {
                                    ui.label(RichText::new("No recent projects yet.").color(p.dim));
                                    return;
                                }
                                let mut selected = None;
                                eg::ScrollArea::vertical()
                                    .id_salt("launcher_recent")
                                    .max_height(260.0)
                                    .show(ui, |ui| {
                                        for path in &self.prefs.recent {
                                            let dir = path.parent().unwrap_or(path);
                                            let name = dir
                                                .file_name()
                                                .unwrap_or_default()
                                                .to_string_lossy();
                                            let subtitle = dir.display().to_string();
                                            if theme::tile(ui, &name, false)
                                                .on_hover_text(&subtitle)
                                                .clicked()
                                            {
                                                selected = Some(path.clone());
                                            }
                                            ui.label(
                                                RichText::new(subtitle)
                                                    .small()
                                                    .monospace()
                                                    .color(p.dim),
                                            );
                                            ui.add_space(4.0);
                                        }
                                    });
                                if let Some(path) = selected {
                                    self.open_project(path);
                                }
                            });
                        },
                    );
                });
            });
    }

    pub(crate) fn field_view(&mut self, ui: &mut eg::Ui, title: &str, hint: &str, height: f32) {
        let p = Palette::from_ui(ui);
        eg::Frame::new()
            .stroke(eg::Stroke::new(1.0_f32, p.border))
            .inner_margin(eg::Margin::same(1))
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                eg::Frame::new()
                    .fill(p.panel)
                    .inner_margin(eg::Margin::symmetric(13, 7))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(title).strong());
                            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                                if ui
                                    .small_button("Reset camera")
                                    .on_hover_text(hint)
                                    .clicked()
                                {
                                    self.preview.reset_camera();
                                }
                                ui.add(
                                    eg::Label::new(RichText::new(hint).small().color(p.dim))
                                        .truncate(),
                                );
                            });
                        });
                    });
                let size = eg::vec2(ui.available_width(), (height - 53.0).max(180.0));
                let (rect, response) = ui.allocate_exact_size(size, eg::Sense::click_and_drag());
                let visible_rect = rect.intersect(ui.clip_rect());
                if visible_rect.is_positive() {
                    self.viewport = Some(visible_rect);
                    crate::desktop_replay::draw_fps_overlay(
                        ui,
                        visible_rect,
                        self.preview_geometry.robot.as_deref(),
                    );
                    self.preview.camera_input(ui, &response, visible_rect);
                }
            });
    }
}
