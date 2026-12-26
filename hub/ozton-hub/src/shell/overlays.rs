//! Modal surfaces share one keyboard focus scope above the workspace.
use gpui_component::FocusTrapElement;

use super::*;

impl Hub {
    pub(super) fn with_overlays(
        &mut self,
        mut root: Div,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        // Only the frontmost surface participates in keyboard traversal.
        let previous = w.focused(cx);
        let mut overlays = Vec::new();
        if self.model.v5.popover_open {
            overlays.push(("devices", self.device_popover(p, cx).into_any_element()));
        }
        if (self.model.modal_open() && !self.model.palette_open) || self.menu.is_some() {
            overlays.push(("dialog", self.dialog(p, w, cx).into_any_element()));
        }
        if let Some(modal) = self.settings_modal(p, w, cx) {
            overlays.push(("settings", modal.into_any_element()));
        }
        if let Some(dialog) = self.appearance_dialog(p, w, cx) {
            overlays.push(("appearance", dialog.into_any_element()));
        }
        if self.model.palette_open {
            overlays.push((
                "commands",
                self.command_palette(p, w, cx).into_any_element(),
            ));
        }
        if let Some((name, overlay)) = overlays.pop() {
            let (current, focus) = self
                .overlay_focus
                .get_or_insert_with(|| ("", cx.focus_handle()));
            let changed = *current != name;
            *current = name;
            // Preserve focus requested by an input when the overlay opened.
            if (changed && w.focused(cx) == previous)
                || self.focus.is_focused(w)
                || w.focused(cx).is_none()
            {
                focus.focus(w, cx);
            }
            root = root.children(overlays.into_iter().map(|(_, el)| el)).child(
                div()
                    .absolute()
                    .inset_0()
                    .tab_group()
                    .tab_stop(false)
                    .child(overlay)
                    .focus_trap(name, focus),
            );
        } else if let Some((_, focus)) = self.overlay_focus.take() {
            if focus.contains_focused(w, cx) || previous.is_none() {
                self.focus.focus(w, cx);
            }
        }
        root
    }
}
