//! Shared controls for the shell and immediate-mode inspector forms.
use gpui::{prelude::*, *};

use super::icons::icon_sized;
use crate::theme::{ui_px, Palette};

mod button;
pub(crate) use button::Button;

pub(crate) fn interactive(el: Stateful<Div>, p: Palette) -> Stateful<Div> {
    el.cursor_pointer()
        .tab_index(0)
        .on_any_mouse_down(|_, window, _| window.prevent_default())
        .focus_visible(move |s| {
            s.shadow(vec![BoxShadow::new(px(0.), px(0.), p.accent.into())
                .spread_radius(px(2.))
                .inset()])
        })
}

pub(crate) fn toggled(active: bool) -> gpui::accesskit::Toggled {
    if active {
        gpui::accesskit::Toggled::True
    } else {
        gpui::accesskit::Toggled::False
    }
}

pub(crate) fn segments(p: Palette) -> Div {
    div()
        .flex()
        .items_center()
        .gap_0p5()
        .p_0p5()
        .rounded_md()
        .border_1()
        .border_color(p.border)
        .bg(p.bg)
}

pub(crate) fn segment(
    id: impl Into<ElementId>,
    selected: bool,
    enabled: bool,
    p: Palette,
) -> Stateful<Div> {
    div()
        .id(id)
        .role(Role::RadioButton)
        .aria_toggled(toggled(selected))
        .flex()
        .items_center()
        .justify_center()
        .min_w_0()
        .min_h(ui_px(26.))
        .px_2()
        .rounded(ui_px(4.))
        .border_1()
        .border_color(if selected { p.outline } else { rgba(0) })
        .bg(if selected { p.raised } else { rgba(0) })
        .text_size(ui_px(12.))
        .line_height(ui_px(16.))
        .font_weight(FontWeight::MEDIUM)
        .text_color(if !enabled {
            p.dim
        } else if selected {
            p.text
        } else {
            p.muted
        })
        .when(enabled, |el| {
            interactive(el, p)
                .when(!selected, |el| {
                    el.hover(move |s| s.bg(p.panel).text_color(p.text))
                })
                .active(move |s| s.bg(p.raised))
        })
}

pub(crate) fn checkbox(
    id: impl Into<ElementId>,
    checked: bool,
    enabled: bool,
    p: Palette,
) -> Stateful<Div> {
    let mark = if enabled { p.accent } else { p.muted };
    div()
        .id(id)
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
}
