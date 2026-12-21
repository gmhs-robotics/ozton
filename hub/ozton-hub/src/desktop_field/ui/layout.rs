//! Session layout and window actions.
use eframe::egui as eg;

use super::super::{Source, SplitMode, Workspace};

impl Workspace {
    fn split_menu(&mut self, ui: &mut eg::Ui) {
        let multiple = self.tabs.iter().filter(|tab| !tab.detached).count() > 1;
        for (mode, name) in [
            (SplitMode::Single, "Single view"),
            (SplitMode::SplitRight, "Split right"),
            (SplitMode::SplitBelow, "Split below"),
        ] {
            if ui
                .add_enabled(
                    multiple || mode == SplitMode::Single,
                    eg::SelectableLabel::new(!self.tiled && self.split_mode == mode, name),
                )
                .clicked()
            {
                self.set_split(mode);
                ui.close_menu();
            }
        }
        if ui
            .add_enabled(
                multiple,
                eg::SelectableLabel::new(self.tiled, "Tile pinned"),
            )
            .clicked()
        {
            let tiled = !self.tiled;
            self.set_split(SplitMode::Single);
            self.tiled = tiled;
            ui.close_menu();
        }

        if let Some(tab) = self.active.and_then(|id| self.tab_mut(id)) {
            ui.checkbox(&mut tab.pinned, "Pin for tiling");
        }
    }

    pub(super) fn layout_menu(&mut self, ui: &mut eg::Ui) {
        ui.menu_button("Split and tile", |ui| self.split_menu(ui));
        let mut timeline = !self.hide_timeline;
        if ui.checkbox(&mut timeline, "Timeline").changed() {
            self.hide_timeline = !timeline;
        }
        if ui.button("Reset layout").clicked() {
            self.reset_layout();
            ui.close_menu();
        }
        ui.separator();
        if ui.button("Compare poses").clicked() {
            self.comparison.open = true;
            ui.close_menu();
        }
        let Some(id) = self.active else { return };
        let Some(tab) = self.tab_mut(id) else { return };
        if ui
            .button(if tab.detached {
                "Attach to main window"
            } else {
                "Detach window"
            })
            .clicked()
        {
            tab.detached = !tab.detached;
            ui.close_menu();
        }
        if matches!(tab.source, Source::Replay { .. } | Source::Camera(_))
            && ui.button("New view of session").clicked()
        {
            self.new_view_of(id);
            ui.close_menu();
        }
        if ui.button("Close session").clicked() {
            self.request_close(id);
            ui.close_menu();
        }
    }
}
