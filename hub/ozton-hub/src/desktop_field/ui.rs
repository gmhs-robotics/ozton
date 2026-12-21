//! Field viewport, session toolbar, split panes, inspector, and playback layout.
mod companion_menu;
mod layout;
mod panes;
mod source_controls;
mod toolbar;

use eframe::egui as eg;

use super::Source;
use crate::{
    desktop_shell::Page,
    theme::{self, Palette},
    App,
};

impl App {
    pub(crate) fn field_workspace_ui(&mut self, ctx: &eg::Context) {
        for tab in &mut self.field.tabs {
            tab.viewport = None;
        }
        self.prepare_field_geometry();

        let layout = theme::responsive_layout(ctx.screen_rect().width());
        if !self.field.tabs.is_empty() {
            self.session_toolbar(ctx, layout.inspector_overlay);
        }
        if self.field.active.is_some() && layout.show_inspector && !self.field.hide_sidebar {
            self.field_inspector_panel(ctx);
        } else if self.field.active.is_some()
            && layout.inspector_overlay
            && self.field.show_inspector_drawer
        {
            self.field_inspector_drawer(ctx);
        }

        let hide_timeline = self.field.hide_timeline;
        let accepts_shortcuts = !self.modal_open() && self.field.pending_close.is_none();
        if let Some(tab) = self.field.active.and_then(|id| self.field.tab_mut(id)) {
            tab.timeline_panel(ctx, hide_timeline, accepts_shortcuts);
        }

        eg::CentralPanel::default()
            .frame(eg::Frame::NONE.fill(Palette::from_ui_context(ctx).deep))
            .show(ctx, |ui| {
                if self.field.tabs.is_empty() {
                    ui.vertical_centered(|ui| {
                        ui.add_space((ui.available_height() * 0.5 - 60.0).max(0.0));
                        ui.heading("Start a field session");
                        ui.weak(if self.project.is_some() {
                            "Connect a robot or phone, run a simulation, or replay a recording."
                        } else {
                            "Connect over USB or replay a recording. Open a project for phone capture or simulation."
                        });
                        ui.add_space(8.0);
                        self.source_menu(ui, true);
                    });
                } else {
                    self.field.viewports(ui);
                }
            });

        self.detached_windows_ui(ctx);
        self.field.pairing_window(ctx);
        if let Some((tab_id, time)) = self.field.comparison.ui(ctx, &self.field.tabs) {
            if let Some(tab) = self.field.tab_mut(tab_id) {
                tab.replay.seek(time);
            }
            self.field.focus(tab_id);
            ctx.request_repaint();
        }
        self.safe_close_dialog(ctx);
    }

    fn field_inspector_panel(&mut self, ctx: &eg::Context) {
        let palette = Palette::from_ui_context(ctx);
        eg::SidePanel::right("field_sidebar")
            .resizable(true)
            .default_width(288.0)
            .width_range(256.0..=(ctx.screen_rect().width() - 480.0).min(400.0))
            .frame(
                eg::Frame::new()
                    .fill(palette.panel)
                    .stroke(eg::Stroke::new(1.0_f32, palette.border))
                    .inner_margin(eg::Margin::same(12)),
            )
            .show(ctx, |ui| self.inspector_body(ui));
    }

    fn field_inspector_drawer(&mut self, ctx: &eg::Context) {
        let mut open = self.field.show_inspector_drawer;
        eg::Window::new("Inspector")
            .open(&mut open)
            .resizable(true)
            .default_width(288.0)
            .max_height((ctx.screen_rect().height() - 156.0).max(100.0))
            .anchor(eg::Align2::RIGHT_TOP, eg::vec2(-8.0, 96.0))
            .show(ctx, |ui| self.inspector_body(ui));
        self.field.show_inspector_drawer = open;
    }

    fn inspector_body(&mut self, ui: &mut eg::Ui) {
        if let Some(id) = self.field.active {
            ui.push_id(id, |ui| {
                eg::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        theme::inspector_eyebrow(ui, "SESSION");
                        self.source_controls(ui, id);
                        ui.add_space(8.0);
                        if let Some(tab) = self.field.tab_mut(id) {
                            tab.summary_inspector(ui);
                            tab.properties(ui);
                        }
                    });
            });
        }
    }

    fn safe_close_dialog(&mut self, ctx: &eg::Context) {
        let Some(id) = self.field.pending_close else {
            return;
        };
        let title = self
            .field
            .tabs
            .iter()
            .find(|t| t.id == id)
            .map(|t| t.title())
            .unwrap_or_else(|| "Active session".into());
        let mut choice = None;
        eg::Window::new("Active session running")
            .collapsible(false)
            .resizable(false)
            .max_width(440.0)
            .anchor(eg::Align2::CENTER_CENTER, eg::Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(format!(
                    "“{title}” is still running. Keep the session open or stop and close it?"
                ));
                ui.add_space(12.0);
                ui.horizontal(|ui| {
                    if theme::v2_button(ui, "Keep running", theme::ButtonVariant::Secondary)
                        .clicked()
                    {
                        choice = Some(0);
                    }
                    if theme::v2_button(ui, "Stop and close", theme::ButtonVariant::Danger)
                        .clicked()
                    {
                        choice = Some(1);
                    }
                    if theme::v2_button(ui, "Cancel", theme::ButtonVariant::Quiet).clicked() {
                        choice = Some(2);
                    }
                });
            });
        match choice {
            Some(0) => {
                // Keep session available in the session picker; switch focus away if possible.
                if let Some(other) = self.field.tabs.iter().find(|t| t.id != id).map(|t| t.id) {
                    self.field.focus(other);
                }
                self.field.pending_close = None;
            }
            Some(1) => {
                self.field.pending_close = None;
                self.field.close(id);
            }
            Some(2) => self.field.pending_close = None,
            _ => {}
        }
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
