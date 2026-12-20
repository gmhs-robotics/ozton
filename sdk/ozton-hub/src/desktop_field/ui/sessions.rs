use egui_macroquad::egui as eg;

use super::super::{Source, Workspace};
use crate::{App, theme::Palette};

impl App {
    pub(super) fn session_list(&mut self, ui: &mut eg::Ui) {
        ui.horizontal(|ui| {
            ui.strong("Sessions");
            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                ui.menu_button("Add", |ui| {
                    if ui.button("USB robot").clicked() {
                        self.field.add(Source::Usb(Default::default()));
                        ui.close_menu();
                    }
                    if ui
                        .add_enabled(!self.recordings.busy(), eg::Button::new("Replay…"))
                        .clicked()
                    {
                        self.open_recording();
                        ui.close_menu();
                    }
                    if ui
                        .add_enabled(self.project.is_some(), eg::Button::new("Simulation"))
                        .on_disabled_hover_text("Open a robot project to start a simulation")
                        .clicked()
                    {
                        self.field.add(Source::Simulation(Default::default()));
                        ui.close_menu();
                    }
                });
                ui.menu_button("Companion", |ui| {
                    self.field.companion_menu(ui, &mut self.feedback)
                });
            });
        });
        ui.separator();
        self.field.session_tabs(ui);
    }
}

impl Workspace {
    fn session_tabs(&mut self, ui: &mut eg::Ui) {
        let mut focus = None;
        let mut close = None;
        let reveal_tab = self.reveal_tab.take();
        let palette = Palette::from_ui(ui);
        eg::ScrollArea::vertical()
            .id_salt("field_session_tabs")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if self.tabs.is_empty() {
                    ui.label(eg::RichText::new("No open sessions").color(palette.dim));
                }
                for tab in &mut self.tabs {
                    ui.push_id(tab.id, |ui| {
                        ui.horizontal(|ui| {
                            let mut title = tab.title();
                            if tab.closing {
                                title.push_str(" · finalizing");
                            }
                            let label = session_label(&tab.source);
                            ui.label(eg::RichText::new(label).small().color(palette.dim));
                            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                                ui.menu_button("...", |ui| {
                                    ui.checkbox(&mut tab.pinned, "Pin in tiled view");
                                    let can_close = !tab.closing
                                        && !matches!(&tab.source, Source::Simulation(sim) if sim.building());
                                    if ui.add_enabled(can_close, eg::Button::new("Close session")).clicked() {
                                        close = Some(tab.id);
                                        ui.close_menu();
                                    }
                                }).response.on_hover_text("Session options");
                                let row = eg::vec2(ui.available_width(), 21.0);
                                let button = eg::Button::new(&title)
                                    .selected(self.active == Some(tab.id))
                                    .frame(false)
                                    .min_size(row)
                                    .truncate();
                                let response = ui
                                    .allocate_ui_with_layout(
                                        row,
                                        eg::Layout::top_down(eg::Align::Min),
                                        |ui| ui.add(button),
                                    )
                                    .inner
                                    .on_hover_text(title);
                                if reveal_tab == Some(tab.id) {
                                    response.scroll_to_me(None);
                                }
                                if response.clicked() {
                                    focus = Some(tab.id);
                                }
                            });
                        });
                    });
                }
            });
        if let Some(id) = focus {
            self.focus(id);
        }
        if let Some(id) = close {
            self.close(id);
        }
    }
}

fn session_label(source: &Source) -> &'static str {
    match source {
        Source::Usb(_) => "USB",
        Source::Replay { .. } => "LOG",
        Source::Simulation(_) => "SIM",
        Source::Camera(_) => "CAM",
    }
}
