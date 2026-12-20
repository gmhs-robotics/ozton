//! Field viewport, source list, properties, and playback layout.
mod companion_menu;
mod panes;
mod sessions;
mod source_controls;

use egui_macroquad::egui as eg;

use super::Source;
use crate::{desktop_shell::Page, theme::Palette, App};

impl App {
    pub(crate) fn field_workspace_ui(&mut self, ctx: &eg::Context) {
        for tab in &mut self.field.tabs {
            tab.viewport = None;
        }

        if !self.field.hide_sidebar {
            self.field_sidebar(ctx);
        }
        let hide_timeline = self.field.hide_timeline;
        let accepts_shortcuts = !self.modal_open();
        if let Some(tab) = self.field.active.and_then(|id| self.field.tab_mut(id)) {
            tab.timeline_panel(ctx, hide_timeline, accepts_shortcuts);
        }

        eg::CentralPanel::default()
            .frame(eg::Frame::NONE)
            .show(ctx, |ui| {
                self.field_header(ui);
                self.field.viewports(ui);
            });
    }

    fn field_sidebar(&mut self, ctx: &eg::Context) {
        let palette = Palette::from_ui_context(ctx);
        eg::SidePanel::right("field_sidebar")
            .resizable(true)
            .default_width(308.0)
            .width_range(220.0..=(ctx.screen_rect().width() * 0.48).max(220.0))
            .frame(eg::Frame::side_top_panel(&ctx.style()).fill(palette.panel))
            .show(ctx, |ui| {
                let max = (ui.available_height() * 0.52).max(84.0);
                eg::TopBottomPanel::top("field_sessions")
                    .frame(eg::Frame::NONE)
                    .resizable(true)
                    .height_range(84.0..=max)
                    .default_height(152.0_f32.min(max))
                    .show_inside(ui, |ui| self.session_list(ui));
                ui.add_space(6.0);
                ui.strong("Properties");
                ui.separator();
                if let Some(id) = self.field.active {
                    ui.push_id(id, |ui| {
                        eg::ScrollArea::vertical()
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                self.source_controls(ui, id);
                                if let Some(tab) = self.field.tab_mut(id) {
                                    tab.properties(ui);
                                }
                            });
                    });
                }
            });
    }

    fn field_header(&mut self, ui: &mut eg::Ui) {
        let palette = Palette::from_ui(ui);
        eg::Frame::new()
            .fill(palette.panel)
            .inner_margin(eg::Margin::symmetric(8, 4))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.strong("Viewport");
                    if let Some(id) = self.field.active {
                        if let Some(tab) = self.field.tab_mut(id) {
                            ui.push_id(id, |ui| match &mut tab.source {
                                Source::Camera(view) => view.controls(ui, &mut tab.replay),
                                _ => tab.replay.view_menus(ui),
                            });
                        }
                    }
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        ui.menu_button("Panels", |ui| {
                            let mut sidebar = !self.field.hide_sidebar;
                            if ui
                                .checkbox(&mut sidebar, "Sessions and properties")
                                .changed()
                            {
                                self.field.hide_sidebar = !sidebar;
                            }
                            let mut timeline = !self.field.hide_timeline;
                            if ui.checkbox(&mut timeline, "Timeline").changed() {
                                self.field.hide_timeline = !timeline;
                            }
                        });
                        ui.add_enabled_ui(self.field.tabs.len() > 1, |ui| {
                            ui.toggle_value(&mut self.field.tiled, "Tile")
                                .on_hover_text(
                                    "Show the selected session and pinned sessions together",
                                );
                        });
                    });
                });
            });
    }

    pub(crate) fn update_sim_input(&mut self, ctx: &eg::Context) {
        let active = (self.page == Page::Field && !self.modal_open())
            .then_some(self.field.active)
            .flatten();
        for tab in &mut self.field.tabs {
            if let Source::Simulation(sim) = &mut tab.source {
                sim.poll_driver_input(ctx, Some(tab.id) == active);
            }
        }
    }
}
