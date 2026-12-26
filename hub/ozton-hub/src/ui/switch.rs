//! Ozton-themed GPUI Kit switch.

use gpui::*;
use gpui_component::{switch::Switch as KitSwitch, Disableable as _};

/// Convenience pill toggle switch bound directly to a view callback.
pub(crate) fn toggle_switch<V: 'static>(
    id: impl Into<ElementId>,
    checked: bool,
    enabled: bool,
    cx: &Context<V>,
    on_toggle: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
) -> KitSwitch {
    KitSwitch::new(id)
        .checked(checked)
        .disabled(!enabled)
        .on_change(cx.listener(move |view, _, w, cx| {
            on_toggle(view, w, cx);
            cx.notify();
        }))
}
