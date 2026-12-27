//! Focus a simulation without changing its tab, camera, panels, or field switch.
use gpui::*;

use super::Hub;
mod bar;

pub(super) struct Fullscreen {
    id: u64,
    entered_native: bool,
    brain_hidden: bool,
}

impl Hub {
    pub(crate) fn driver_id(&self) -> Option<u64> {
        self.driver.as_ref().map(|view| view.id)
    }

    pub(super) fn driver_target(&self) -> Option<u64> {
        self.model.controller_target().filter(|id| {
            self.model
                .field
                .tabs
                .iter()
                .any(|tab| tab.id == *id && !tab.detached)
        })
    }

    pub(crate) fn toggle_driver_view(&mut self, w: &mut Window, cx: &mut Context<Self>) {
        if let Some(view) = self.driver.take() {
            self.brain.set_hidden(view.id, view.brain_hidden);
            if view.entered_native && w.is_fullscreen() {
                w.toggle_fullscreen();
            }
        } else if let Some(id) = self.driver_target() {
            let entered_native = !w.is_fullscreen();
            self.driver = Some(Fullscreen {
                id,
                entered_native,
                brain_hidden: self.brain.is_hidden(id),
            });
            if self.brain.dock == crate::workspaces::field::brain_overlay::BrainDock::Corner {
                self.brain.set_hidden(id, true);
            }
            if entered_native {
                w.toggle_fullscreen();
            }
        }
        self.focus.focus(w, cx);
        cx.notify();
    }

    pub(super) fn sync_driver_view(&mut self, w: &mut Window, cx: &mut Context<Self>) {
        let target = self.driver_target();
        if self.driver.is_some() && self.driver_id() != target {
            self.toggle_driver_view(w, cx);
        }
    }
}
