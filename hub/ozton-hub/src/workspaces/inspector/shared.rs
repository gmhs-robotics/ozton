//! Shared formatting, color, and Hub seek helpers for the Robot Inspector window.

use gpui::{prelude::*, *};

use crate::{
    shell::Hub,
    theme::{self, ui_px, Palette},
    workspaces::field::Source,
};

pub(super) fn with_alpha(c: Rgba, a: f32) -> Rgba {
    Rgba { a, ..c }
}

pub(super) fn format_timestamp(t: f64) -> String {
    format!("{t:.3}s")
}

pub(super) fn format_duration(seconds: f64) -> String {
    let s = seconds.max(0.0);
    if s < 0.001 {
        format!("{:.0} us", s * 1_000_000.0)
    } else if s < 1.0 {
        format!("{:.1} ms", s * 1_000.0)
    } else {
        format!("{s:.2} s")
    }
}

pub(super) fn seek_field(
    owner: &WeakEntity<Hub>,
    tab_id: Option<u64>,
    timestamp_s: f64,
    cx: &mut App,
) {
    owner
        .update(cx, |hub, cx| {
            let id = tab_id.or(hub.model.field.active);
            if let Some(id) = id {
                if let Some(tab) = hub.model.field.tab_mut(id) {
                    if !matches!(tab.source, Source::Camera(_)) {
                        tab.replay.seek(timestamp_s.max(0.0));
                    }
                }
            }
            cx.notify();
        })
        .ok();
}

pub(super) fn section_header(title: impl Into<String>, right: Option<String>, p: Palette) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .px_2p5()
        .py_1()
        .bg(p.panel)
        .border_b_1()
        .border_color(p.border)
        .child(
            div()
                .text_size(ui_px(10.5))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.muted)
                .child(title.into()),
        )
        .when_some(right, |el, text| {
            el.child(
                div()
                    .font_family(theme::mono_font())
                    .text_size(ui_px(10.))
                    .text_color(p.dim)
                    .child(text),
            )
        })
}

pub(super) fn empty_state(title: &str, detail: &str, p: Palette) -> Div {
    div()
        .flex_1()
        .flex()
        .flex_col()
        .items_center()
        .justify_center()
        .gap_1()
        .p_6()
        .child(
            div()
                .text_size(ui_px(12.5))
                .font_weight(FontWeight::MEDIUM)
                .text_color(p.muted)
                .child(title.to_owned()),
        )
        .child(
            div()
                .text_size(ui_px(11.))
                .text_color(p.dim)
                .child(detail.to_owned()),
        )
}

pub(super) fn filter_chip(
    id: impl Into<ElementId>,
    label: impl Into<SharedString>,
    active: bool,
    accent: Rgba,
    p: Palette,
) -> Stateful<Div> {
    crate::ui::interactive(div().id(id), p)
        .px_2()
        .h(ui_px(22.))
        .flex()
        .flex_none()
        .items_center()
        .rounded_sm()
        .border_1()
        .text_size(ui_px(11.))
        .font_weight(if active {
            FontWeight::MEDIUM
        } else {
            FontWeight::NORMAL
        })
        .when_else(
            active,
            |el| {
                el.bg(with_alpha(accent, 0.16))
                    .border_color(with_alpha(accent, 0.55))
                    .text_color(p.text)
            },
            |el| {
                el.bg(rgba(0))
                    .border_color(rgba(0))
                    .text_color(p.muted)
                    .hover(move |s| s.bg(p.raised).text_color(p.text))
            },
        )
        .child(label.into())
}
