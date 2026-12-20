use egui_macroquad::egui as eg;

use super::super::{Source, Workspace};

impl Workspace {
    pub(super) fn tab_strip(&mut self, ui: &mut eg::Ui) {
        let mut focus = None;
        let mut close = None;
        let reveal_tab = self.reveal_tab.take();
        eg::ScrollArea::horizontal().id_salt("source_tab_strip").show(ui, |ui| {
            ui.horizontal(|ui| {
                for tab in &mut self.tabs {
                    ui.push_id(tab.id, |ui| {
                        let mut title = tab.title();
                        if tab.closing {
                            title.push_str(" · finalizing");
                        }
                        let response = ui.selectable_label(self.active == Some(tab.id), title);
                        if reveal_tab == Some(tab.id) {
                            response.scroll_to_me(None);
                        }
                        if response.clicked() {
                            focus = Some(tab.id);
                        }
                        if self.tiled {
                            ui.toggle_value(&mut tab.pinned, "Pin").on_hover_text("Keep this tab visible in Tile mode");
                        }
                        let can_close = !tab.closing && !matches!(&tab.source, Source::Simulation(sim) if sim.building());
                        if ui.add_enabled(can_close, eg::Button::new("×").small()).on_hover_text("Close tab").clicked() {
                            close = Some(tab.id);
                        }
                        ui.separator();
                    });
                }
            });
        });
        if let Some(id) = focus {
            self.focus(id);
        }
        if let Some(id) = close {
            self.close(id);
        }
    }
}
