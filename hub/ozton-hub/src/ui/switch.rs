//! Ozton-themed GPUI Kit switch.

use gpui::{prelude::*, *};
use gpui_component::{switch::Switch as KitSwitch, Disableable as _};

use crate::theme::Palette;

/// Pill toggle switch (`36×20` track + spring-animated thumb) backed by `gpui-component`.
///
/// The checked track uses `p.accent`. Unchecked track and thumb colors currently
/// come from `gpui_component::Theme::tokens` (`switch` / `switch_thumb`).
#[derive(IntoElement)]
pub(crate) struct Switch {
    id: ElementId,
    checked: bool,
    enabled: bool,
    p: Palette,
}

impl Switch {
    pub(crate) fn new(id: impl Into<ElementId>, checked: bool, p: Palette) -> Self {
        Self {
            id: id.into(),
            checked,
            enabled: true,
            p,
        }
    }

    pub(crate) fn enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        self
    }

    pub(crate) fn into_component(self) -> KitSwitch {
        KitSwitch::new(self.id)
            .checked(self.checked)
            .disabled(!self.enabled)
            .color(self.p.accent)
    }
}

impl RenderOnce for Switch {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_component()
    }
}

/// Convenience pill toggle switch bound directly to a view callback.
pub(crate) fn toggle_switch<V: 'static>(
    id: impl Into<ElementId>,
    checked: bool,
    enabled: bool,
    p: Palette,
    cx: &Context<V>,
    on_toggle: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
) -> KitSwitch {
    Switch::new(id, checked, p)
        .enabled(enabled)
        .into_component()
        .on_change(cx.listener(move |view, _, w, cx| {
            on_toggle(view, w, cx);
            cx.notify();
        }))
}
