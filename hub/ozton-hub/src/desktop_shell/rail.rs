//! Blender-style vertical icon tab rail attached to the left edge of sidebars and panels.
use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;

use super::icons::icon;
use crate::theme::{ui_px, Palette};

#[derive(Clone, Copy)]
pub(crate) struct RailItem {
    pub glyph: &'static str,
    pub label: &'static str,
    pub dot: Option<Rgba>,
}

impl RailItem {
    pub(crate) const fn new(glyph: &'static str, label: &'static str) -> Self {
        Self {
            glyph,
            label,
            dot: None,
        }
    }

    pub(crate) const fn with_dot(mut self, color: Option<Rgba>) -> Self {
        self.dot = color;
        self
    }
}

/// Renders a sleek vertical icon strip flush against the left edge of a panel or sidebar.
pub(crate) fn vertical_rail<V: 'static>(
    scope: &'static str,
    items: &[RailItem],
    selected: usize,
    p: Palette,
    cx: &Context<V>,
    on_select: impl Fn(&mut V, usize, &mut Window, &mut Context<V>) + Clone + 'static,
) -> Div {
    let mut rail = div()
        .flex()
        .flex_col()
        .flex_none()
        .items_center()
        .w(ui_px(38.))
        .py_1p5()
        .gap_1()
        .bg(p.bg)
        .border_r_1()
        .border_color(p.border);

    for (idx, item) in items.iter().copied().enumerate() {
        let active = idx == selected;
        let on_select = on_select.clone();
        let label = item.label;
        rail = rail.child(
            div()
                .id((scope, idx))
                .relative()
                .w(ui_px(38.))
                .h(ui_px(34.))
                .flex()
                .items_center()
                .justify_center()
                .map(|el| super::controls::interactive(el, p))
                .role(Role::Tab)
                .aria_selected(active)
                .aria_label(label)
                .bg(if active { p.panel } else { rgba(0x00000000) })
                .when(!active, |el| el.hover(move |s| s.bg(p.raised)))
                .tooltip(move |w, cx| Tooltip::new(label).build(w, cx))
                .when(active, |el| {
                    el.child(
                        div()
                            .absolute()
                            .left_0()
                            .top(ui_px(5.))
                            .bottom(ui_px(5.))
                            .w(ui_px(2.5))
                            .rounded_r_sm()
                            .bg(p.accent),
                    )
                })
                .child(icon(item.glyph, if active { p.accent } else { p.dim }))
                .when_some(item.dot, |el, dot| {
                    el.child(
                        div()
                            .absolute()
                            .top(ui_px(5.))
                            .right(ui_px(5.))
                            .size(ui_px(6.))
                            .rounded_full()
                            .bg(dot),
                    )
                })
                .on_click(cx.listener(move |view, _, w, cx| {
                    on_select(view, idx, w, cx);
                    cx.notify();
                })),
        );
    }

    rail
}
