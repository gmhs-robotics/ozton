//! Session layout and window actions.
use super::super::{Source, SplitMode, Workspace};
use crate::Form;

impl Workspace {
    fn split_menu(&mut self, ui: &mut Form) {
        let multiple = self.tabs.iter().filter(|tab| !tab.detached).count() > 1;
        for (mode, name) in [
            (SplitMode::Single, "Single view"),
            (SplitMode::SplitRight, "Split right"),
            (SplitMode::SplitBelow, "Split below"),
        ] {
            if ui.action(
                multiple || mode == SplitMode::Single,
                !self.tiled && self.split_mode == mode,
                name,
            ) {
                self.set_split(mode);
            }
        }
        if ui.action(multiple, self.tiled, "Tile pinned") {
            let tiled = !self.tiled;
            self.set_split(SplitMode::Single);
            self.tiled = tiled;
        }

        if let Some(tab) = self.active.and_then(|id| self.tab_mut(id)) {
            ui.toggle(&mut tab.pinned, "Pin for tiling");
        }
    }

    pub(crate) fn layout_menu(&mut self, ui: &mut Form) -> bool {
        ui.menu("Split and tile", |ui| self.split_menu(ui));
        let mut timeline = !self.hide_timeline;
        if ui.toggle(&mut timeline, "Timeline") {
            self.hide_timeline = !timeline;
        }
        if ui.button("Reset layout") {
            self.reset_layout();
            return true;
        }
        ui.separator();
        if ui.button("Compare poses") {
            self.comparison.open = true;
            return true;
        }
        let Some(id) = self.active else { return false };
        let Some(tab) = self.tab_mut(id) else {
            return false;
        };
        if ui.button(if tab.detached {
            "Attach to main window"
        } else {
            "Detach window"
        }) {
            tab.detached = !tab.detached;
            return true;
        }
        if matches!(tab.source, Source::Replay { .. } | Source::Camera(_))
            && ui.button("New view of session")
        {
            self.new_view_of(id);
            return true;
        }
        if ui.button("Close session") {
            self.request_close(id);
            return true;
        }

        false
    }
}
