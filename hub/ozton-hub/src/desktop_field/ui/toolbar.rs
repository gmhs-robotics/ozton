//! Keep source and layout controls independent of the number and length of session names.
use eframe::egui as eg;

use super::super::{Data, Source, Tab, Workspace};
use crate::{theme::Palette, App};

impl App {
    pub(super) fn source_menu(&mut self, ui: &mut eg::Ui, primary: bool) {
        let p = Palette::from_ui(ui);
        let mut button = eg::Button::new("+ Source");
        if primary {
            button = eg::Button::new(eg::RichText::new("Add source").strong().color(p.on_action))
                .fill(p.accent);
        }
        eg::menu::menu_custom_button(ui, button, |ui| {
            if ui.button("USB robot").clicked() {
                self.field.add(Source::Usb(Default::default()));
                self.field.reveal_controls(ui);
                ui.close_menu();
            }
            ui.menu_button("Phone camera", |ui| self.field.companion_menu(ui));
            if ui
                .add_enabled(self.project.is_some(), eg::Button::new("Simulation"))
                .on_disabled_hover_text("Open a robot project to simulate it")
                .clicked()
            {
                self.field.add(Source::Simulation(Default::default()));
                self.field.reveal_controls(ui);
                ui.close_menu();
            }
            if ui
                .add_enabled(
                    !self.recordings.busy(),
                    eg::Button::new("Replay recording…"),
                )
                .on_hover_text("Ctrl+O")
                .clicked()
            {
                self.open_recording();
                ui.close_menu();
            }
        });
    }

    pub(super) fn session_toolbar(&mut self, ctx: &eg::Context, drawer: bool) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::top("session_controls")
            .exact_height(44.0)
            .frame(
                eg::Frame::new()
                    .fill(p.bg)
                    .inner_margin(eg::Margin::symmetric(12, 6)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    let width = ui.available_width();
                    self.source_menu(ui, false);
                    self.field
                        .session_picker(ui, (width - 276.0).clamp(88.0, 264.0));
                    let nested = ui.available_width() < 440.0;
                    if !nested {
                        self.field.view_controls(ui);
                    }
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        if width >= 380.0 {
                            self.field.inspector_toggle(ui, drawer);
                        }
                        ui.menu_button("Layout", |ui| {
                            if width < 380.0 {
                                self.field.inspector_toggle(ui, drawer);
                            }
                            if nested {
                                self.field.view_controls(ui);
                                ui.separator();
                            }
                            self.field.layout_menu(ui);
                        });
                    });
                });
            });
    }
}

impl Workspace {
    fn reveal_controls(&mut self, ui: &eg::Ui) {
        self.hide_sidebar = false;
        self.show_inspector_drawer =
            crate::theme::responsive_layout(ui.ctx().screen_rect().width()).inspector_overlay;
    }

    fn inspector_toggle(&mut self, ui: &mut eg::Ui, drawer: bool) {
        if drawer {
            ui.toggle_value(&mut self.show_inspector_drawer, "Inspector");
        } else {
            let mut visible = !self.hide_sidebar;
            ui.toggle_value(&mut visible, "Inspector");
            self.hide_sidebar = !visible;
        }
    }

    fn session_picker(&mut self, ui: &mut eg::Ui, width: f32) {
        let title = self
            .tabs
            .iter()
            .find(|tab| Some(tab.id) == self.active)
            .map(session_label)
            .unwrap_or_else(|| "Sessions".to_owned());
        let mut focus = None;
        ui.allocate_ui(eg::vec2(width, 32.0), |ui| {
            eg::ComboBox::from_id_salt("sessions")
                .width(width)
                .selected_text(&title)
                .truncate()
                .show_ui(ui, |ui| {
                    ui.set_width(292.0);
                    for tab in &self.tabs {
                        let label = session_label(tab);
                        if ui
                            .add(
                                eg::Button::new(&label)
                                    .truncate()
                                    .selected(self.active == Some(tab.id)),
                            )
                            .on_hover_text(label)
                            .clicked()
                        {
                            focus = Some(tab.id);
                        }
                    }
                })
                .response
                .on_hover_text(title);
        });
        if let Some(id) = focus {
            self.focus(id);
        }
    }

    fn view_controls(&mut self, ui: &mut eg::Ui) {
        if let Some(tab) = self.active.and_then(|id| self.tab_mut(id)) {
            let default_view = tab.default_view();
            ui.push_id(tab.id, |ui| match &mut tab.source {
                Source::Camera(view) => view.controls(ui, &mut tab.replay),
                source => {
                    tab.replay
                        .view_menus(ui, default_view, matches!(source, Source::Simulation(_)))
                }
            });
        }
    }
}

fn session_label(tab: &Tab) -> String {
    let status = match &tab.data {
        _ if tab.detached => "Detached · ",
        Some(Data::Telemetry(data)) if data.streaming && tab.replay.follow_live => "Live · ",
        Some(Data::Telemetry(_)) if tab.replay.is_playing() => "Playing · ",
        _ => "",
    };
    format!("{} · {status}{}", tab.id, tab.title())
}
