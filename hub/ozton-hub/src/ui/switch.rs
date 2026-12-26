//! Unified Switch (pill toggle) and Checkbox primitives.

use gpui::{prelude::*, *};

use super::{icons::icon_sized, interactive, toggled};
use crate::theme::{ui_px, Palette};

/// Pill toggle switch (`36×20` rounded-full track + circular thumb).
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

    pub(crate) fn into_div(self) -> Stateful<Div> {
        let p = self.p;
        let checked = self.checked;
        let thumb_color = if checked { p.on_action } else { p.text };
        div()
            .id(self.id)
            .role(Role::Switch)
            .aria_toggled(toggled(checked))
            .w(ui_px(36.))
            .h(ui_px(20.))
            .px(px(2.))
            .rounded_full()
            .flex()
            .items_center()
            .when_else(checked, |el| el.justify_end(), |el| el.justify_start())
            .bg(if checked { p.accent } else { p.raised })
            .border_1()
            .border_color(if checked { p.accent } else { p.border })
            .when(!self.enabled, |el| el.opacity(0.45))
            .when(self.enabled, |el| {
                interactive(el, p).hover(move |s| {
                    if checked {
                        s.opacity(0.92)
                    } else {
                        s.border_color(p.outline)
                    }
                })
            })
            .child(div().size(ui_px(14.)).rounded_full().bg(thumb_color))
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
) -> Stateful<Div> {
    Switch::new(id, checked, p)
        .enabled(enabled)
        .into_div()
        .when(enabled, |el| {
            el.on_click(cx.listener(move |view, _, w, cx| {
                on_toggle(view, w, cx);
                cx.notify();
            }))
        })
}

/// Checkbox primitive with accessible `CheckBox` role and optional inline label.
pub(crate) struct Checkbox {
    id: ElementId,
    checked: bool,
    enabled: bool,
    p: Palette,
    label: Option<SharedString>,
}

impl Checkbox {
    pub(crate) fn new(id: impl Into<ElementId>, checked: bool, p: Palette) -> Self {
        Self {
            id: id.into(),
            checked,
            enabled: true,
            p,
            label: None,
        }
    }

    pub(crate) fn enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        self
    }

    pub(crate) fn label(mut self, label: impl Into<SharedString>) -> Self {
        self.label = Some(label.into());
        self
    }

    pub(crate) fn into_div(self) -> Stateful<Div> {
        let p = self.p;
        let checked = self.checked;
        let enabled = self.enabled;
        let mark = if enabled { p.accent } else { p.muted };
        div()
            .id(self.id)
            .role(Role::CheckBox)
            .aria_toggled(toggled(checked))
            .flex()
            .items_center()
            .gap_2()
            .min_h(ui_px(28.))
            .rounded_md()
            .text_size(ui_px(13.))
            .text_color(if enabled { p.text } else { p.dim })
            .when(enabled, |el| {
                interactive(el, p).hover(move |s| s.bg(p.raised))
            })
            .child(
                div()
                    .size(ui_px(16.))
                    .flex_none()
                    .rounded_sm()
                    .border_1()
                    .flex()
                    .items_center()
                    .justify_center()
                    .border_color(if checked { mark } else { p.outline })
                    .bg(if checked { mark } else { p.bg })
                    .when(checked, |el| {
                        el.child(icon_sized(
                            "check",
                            if enabled { p.on_action } else { p.panel },
                            13.,
                        ))
                    }),
            )
            .when_some(self.label, |el, label| {
                el.child(div().min_w_0().child(label))
            })
    }
}

/// Convenience checkbox builder matching the existing `controls::checkbox` signature.
pub(crate) fn checkbox(
    id: impl Into<ElementId>,
    checked: bool,
    enabled: bool,
    p: Palette,
) -> Stateful<Div> {
    Checkbox::new(id, checked, p).enabled(enabled).into_div()
}
