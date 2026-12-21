//! Field viewport, session tab strip, split panes, inspector, and playback layout.
mod companion_menu;
mod panes;
mod sessions;
mod source_controls;

use eframe::egui as eg;

use super::{Source, SplitMode};
use crate::{
    App,
    desktop_shell::Page,
    theme::{self, Palette},
};

impl App {
    pub(crate) fn field_workspace_ui(&mut self, ctx: &eg::Context) {
        for tab in &mut self.field.tabs {
            tab.viewport = None;
        }
        self.prepare_field_geometry();

        let layout = theme::responsive_layout(ctx.screen_rect().width());
        if layout.show_inspector && !self.field.hide_sidebar {
            self.field_inspector_panel(ctx);
        } else if layout.inspector_overlay && self.field.show_inspector_drawer {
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
                self.session_tab_strip(ui, layout.inspector_overlay);
                self.field_header(ui, layout.inspector_overlay);
                self.field.viewports(ui);
            });

        self.detached_windows_ui(ctx);
        self.safe_close_dialog(ctx);
    }

    fn session_tab_strip(&mut self, ui: &mut eg::Ui, _compact: bool) {
        let p = Palette::from_ui(ui);
        let mut focus = None;
        let mut close = None;
        let mut duplicate = None;
        let mut toggle_detach = None;
        eg::Frame::new()
            .fill(p.panel)
            .stroke(eg::Stroke::new(1.0_f32, p.border))
            .inner_margin(eg::Margin::symmetric(0, 0))
            .show(ui, |ui| {
                ui.set_height(44.0);
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;
                    eg::ScrollArea::horizontal()
                        .id_salt("viewer_tab_strip")
                        .show(ui, |ui| {
                            ui.horizontal_centered(|ui| {
                                for tab in &self.field.tabs {
                                    let active = self.field.active == Some(tab.id);
                                    let bg = if active {
                                        theme::rgb(0x292C34)
                                    } else {
                                        eg::Color32::TRANSPARENT
                                    };
                                    let fg = if active { p.text } else { p.muted };
                                    let frame = eg::Frame::new()
                                        .fill(bg)
                                        .inner_margin(eg::Margin::symmetric(12, 10));
                                    let resp = frame
                                        .show(ui, |ui| {
                                            ui.horizontal(|ui| {
                                                let title_btn = ui.add(
                                                    eg::Button::new(
                                                        eg::RichText::new(tab.title())
                                                            .size(14.0)
                                                            .color(fg),
                                                    )
                                                    .frame(false),
                                                );
                                                if title_btn.clicked() {
                                                    focus = Some(tab.id);
                                                }
                                                title_btn.context_menu(|ui| {
                                                    if matches!(
                                                        tab.source,
                                                        Source::Replay { .. } | Source::Camera(_)
                                                    ) && ui.button("New view of session").clicked()
                                                    {
                                                        duplicate = Some(tab.id);
                                                        ui.close_menu();
                                                    }
                                                    let detach_label = if tab.detached {
                                                        "Attach to main window"
                                                    } else {
                                                        "Detach into OS window"
                                                    };
                                                    if ui.button(detach_label).clicked() {
                                                        toggle_detach = Some(tab.id);
                                                        ui.close_menu();
                                                    }
                                                    if ui.button("Close view").clicked() {
                                                        close = Some(tab.id);
                                                        ui.close_menu();
                                                    }
                                                });
                                                ui.add_space(6.0);
                                                if ui
                                                    .add(
                                                        eg::Button::new(
                                                            eg::RichText::new("×")
                                                                .size(14.0)
                                                                .color(p.muted),
                                                        )
                                                        .frame(false),
                                                    )
                                                    .on_hover_text("Close session")
                                                    .clicked()
                                                {
                                                    close = Some(tab.id);
                                                }
                                            });
                                        })
                                        .response;
                                    if active {
                                        let underline = eg::Rect::from_min_max(
                                            eg::pos2(resp.rect.min.x, resp.rect.max.y - 2.0),
                                            resp.rect.max,
                                        );
                                        ui.painter().rect_filled(underline, 0.0, p.accent);
                                    }
                                }
                                ui.add_space(8.0);
                                ui.menu_button(
                                    eg::RichText::new("+").size(18.0).strong().color(p.text),
                                    |ui| {
                                        if ui.button("USB robot").clicked() {
                                            self.field.add(Source::Usb(Default::default()));
                                            ui.close_menu();
                                        }
                                        if ui
                                            .add_enabled(
                                                !self.recordings.busy(),
                                                eg::Button::new("Replay…"),
                                            )
                                            .clicked()
                                        {
                                            self.open_recording();
                                            ui.close_menu();
                                        }
                                        if ui
                                            .add_enabled(
                                                self.project.is_some(),
                                                eg::Button::new("Simulation"),
                                            )
                                            .clicked()
                                        {
                                            self.field.add(Source::Simulation(Default::default()));
                                            ui.close_menu();
                                        }
                                        ui.separator();
                                        ui.menu_button("Companion camera", |ui| {
                                            self.field.companion_menu(ui);
                                        });
                                    },
                                );
                            });
                        });
                });
            });
        if let Some(id) = focus {
            self.field.focus(id);
        }
        if let Some(id) = duplicate {
            self.field.new_view_of(id);
        }
        if let Some(id) = toggle_detach {
            if let Some(tab) = self.field.tab_mut(id) {
                tab.detached = !tab.detached;
            }
        }
        if let Some(id) = close {
            self.field.request_close(id);
        }
    }

    fn field_inspector_panel(&mut self, ctx: &eg::Context) {
        let palette = Palette::from_ui_context(ctx);
        eg::SidePanel::right("field_sidebar")
            .resizable(true)
            .default_width(288.0)
            .width_range(256.0..=400.0)
            .frame(
                eg::Frame::new()
                    .fill(palette.bg)
                    .stroke(eg::Stroke::new(1.0_f32, palette.border))
                    .inner_margin(eg::Margin::same(16)),
            )
            .show(ctx, |ui| self.inspector_body(ui));
    }

    fn field_inspector_drawer(&mut self, ctx: &eg::Context) {
        let mut open = self.field.show_inspector_drawer;
        eg::Window::new("Inspector")
            .open(&mut open)
            .resizable(true)
            .default_width(288.0)
            .anchor(eg::Align2::RIGHT_TOP, eg::vec2(-8.0, 56.0))
            .show(ctx, |ui| self.inspector_body(ui));
        self.field.show_inspector_drawer = open;
    }

    fn inspector_body(&mut self, ui: &mut eg::Ui) {
        let p = Palette::from_ui(ui);
        ui.label(eg::RichText::new("Inspector").size(18.0).strong().color(p.text));
        ui.add_space(8.0);
        if self.project.is_none() {
            self.session_list(ui);
            ui.add_space(12.0);
        }
        if let Some(id) = self.field.active {
            ui.push_id(id, |ui| {
                eg::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.source_controls(ui, id);
                        let replay = self.field.replay_cursor();
                        if let Some(tab) = self.field.tab_mut(id) {
                            tab.properties(ui, replay.as_ref());
                        }
                    });
            });
        } else {
            ui.label(eg::RichText::new("No active session").color(p.muted));
        }
    }

    fn field_header(&mut self, ui: &mut eg::Ui, compact_inspector: bool) {
        let palette = Palette::from_ui(ui);
        eg::Frame::new()
            .fill(palette.panel)
            .inner_margin(eg::Margin::symmetric(12, 6))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    if let Some(id) = self.field.active {
                        if let Some(tab) = self.field.tab_mut(id) {
                            ui.push_id(id, |ui| match &mut tab.source {
                                Source::Camera(view) => view.controls(ui, &mut tab.replay),
                                _ => tab.replay.view_menus(ui),
                            });
                        }
                    }
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        if compact_inspector {
                            ui.toggle_value(&mut self.field.show_inspector_drawer, "Inspector");
                        }
                        ui.menu_button("View ▾", |ui| {
                            if ui.button("Reset layout").clicked() {
                                self.field.reset_layout();
                                ui.close_menu();
                            }
                            let mut sidebar = !self.field.hide_sidebar;
                            if ui.checkbox(&mut sidebar, "Inspector").changed() {
                                self.field.hide_sidebar = !sidebar;
                            }
                            let mut timeline = !self.field.hide_timeline;
                            if ui.checkbox(&mut timeline, "Timeline").changed() {
                                self.field.hide_timeline = !timeline;
                            }
                        });
                        ui.menu_button("Split ▾", |ui| {
                            if ui
                                .selectable_label(
                                    self.field.split_mode == SplitMode::Single && !self.field.tiled,
                                    "Single view",
                                )
                                .clicked()
                            {
                                self.field.set_split(SplitMode::Single);
                                ui.close_menu();
                            }
                            if ui
                                .add_enabled(
                                    self.field.tabs.len() > 1,
                                    eg::Button::new("Split right"),
                                )
                                .clicked()
                            {
                                self.field.set_split(SplitMode::SplitRight);
                                ui.close_menu();
                            }
                            if ui
                                .add_enabled(
                                    self.field.tabs.len() > 1,
                                    eg::Button::new("Split below"),
                                )
                                .clicked()
                            {
                                self.field.set_split(SplitMode::SplitBelow);
                                ui.close_menu();
                            }
                            if ui
                                .add_enabled(
                                    self.field.tabs.len() > 1,
                                    eg::Button::new("Tile pinned"),
                                )
                                .clicked()
                            {
                                self.field.split_mode = SplitMode::Single;
                                self.field.tiled = !self.field.tiled;
                                ui.close_menu();
                            }
                            if let Some(id) = self.field.active {
                                let can_dup = self.field.tabs.iter().any(|t| {
                                    t.id == id
                                        && matches!(
                                            t.source,
                                            Source::Replay { .. } | Source::Camera(_)
                                        )
                                });
                                if can_dup {
                                    ui.separator();
                                    if ui.button("New view of session").clicked() {
                                        self.field.new_view_of(id);
                                        ui.close_menu();
                                    }
                                }
                            }
                        });
                    });
                });
            });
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
                    "“{title}” is still running. Keep it running in the navigator or stop and close it?"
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
                // Keep session alive in navigator; switch focus away if possible.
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
