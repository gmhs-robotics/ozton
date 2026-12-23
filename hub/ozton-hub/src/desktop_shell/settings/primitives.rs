//! Reusable T3 Code-inspired settings layout primitives ported to GPUI:
//! `SettingsSection`, `SettingsGroup`, `SettingsRow`, pill switch, segmented picker, and steppers.
use gpui::{prelude::*, *};

use super::super::{icons::icon_sized, Hub};
use crate::theme::{ui_px, Palette};

/// A titled section containing a bordered grouped card with 1px row dividers
/// (mirrors T3 Code's `SettingsSection` + `SettingsGroup`).
pub(super) fn section_block(
    title: impl Into<String>,
    description: Option<&'static str>,
    rows: Vec<AnyElement>,
    p: Palette,
) -> Div {
    let title = title.into();
    let mut card = div()
        .flex()
        .flex_col()
        .w_full()
        .rounded_xl()
        .border_1()
        .border_color(p.border)
        .bg(p.panel)
        .overflow_hidden();

    for (idx, row) in rows.into_iter().enumerate() {
        if idx > 0 {
            card = card.child(div().w_full().h_px().bg(p.border));
        }
        card = card.child(row);
    }

    div()
        .flex()
        .flex_col()
        .w_full()
        .gap_2p5()
        .child(
            div()
                .flex()
                .flex_col()
                .gap_0p5()
                .px_3()
                .child(
                    div()
                        .text_size(ui_px(15.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child(title),
                )
                .when_some(description, |el, desc| {
                    el.child(div().text_size(ui_px(12.)).text_color(p.dim).child(desc))
                }),
        )
        .child(card)
}

/// A single horizontal setting row inside a grouped card (mirrors `SettingsRow`).
pub(super) fn setting_row(
    title: impl Into<String>,
    description: impl Into<String>,
    highlighted: bool,
    control: impl IntoElement,
    p: Palette,
) -> Div {
    let title = title.into();
    let description = description.into();
    div()
        .flex()
        .flex_wrap()
        .items_center()
        .justify_between()
        .gap_x_6()
        .gap_y_2()
        .px_4()
        .py_3p5()
        .when(highlighted, |el| {
            el.bg(p.raised)
                .border_l(px(3.))
                .border_color(p.accent)
                .pl(ui_px(13.))
        })
        .child(
            div()
                .flex_1()
                .flex_basis(ui_px(160.))
                .min_w_0()
                .flex()
                .flex_col()
                .gap_0p5()
                .child(
                    div()
                        .text_size(ui_px(13.5))
                        .font_weight(FontWeight::MEDIUM)
                        .text_color(p.text)
                        .child(title),
                )
                .when(!description.is_empty(), |el| {
                    el.child(
                        div()
                            .text_size(ui_px(12.))
                            .text_color(p.dim)
                            .child(description),
                    )
                }),
        )
        .child(
            div()
                .flex_none()
                .max_w_full()
                .flex()
                .items_center()
                .gap_2()
                .child(control),
        )
}

/// T3 Code-style pill toggle switch (`36x20` rounded-full track + circular thumb).
pub(super) fn toggle_switch(
    id: impl Into<ElementId>,
    checked: bool,
    enabled: bool,
    p: Palette,
    cx: &Context<Hub>,
    on_toggle: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> Stateful<Div> {
    let thumb_color = if checked { p.on_action } else { p.text };
    div()
        .id(id)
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
        .when(!enabled, |el| el.opacity(0.45))
        .when(enabled, |el| {
            el.cursor_pointer()
                .hover(move |s| {
                    if checked {
                        s.opacity(0.92)
                    } else {
                        s.border_color(p.outline)
                    }
                })
                .on_click(cx.listener(move |hub, _, w, cx| {
                    on_toggle(hub, w, cx);
                    cx.notify();
                }))
        })
        .child(div().size(ui_px(14.)).rounded_full().bg(thumb_color))
}

/// Compact segmented control for 2–4 short options.
pub(super) fn segmented_choices<T: Copy + PartialEq + 'static>(
    id_prefix: &'static str,
    options: &[(T, &'static str)],
    current: T,
    p: Palette,
    cx: &Context<Hub>,
    on_select: impl Fn(&mut Hub, T) + Copy + 'static,
) -> Div {
    div()
        .flex()
        .items_center()
        .p(ui_px(2.))
        .gap_0p5()
        .rounded_lg()
        .bg(p.bg)
        .border_1()
        .border_color(p.border)
        .children(options.iter().enumerate().map(|(idx, &(value, label))| {
            let active = value == current;
            div()
                .id((id_prefix, idx))
                .px_2p5()
                .py_1()
                .rounded_md()
                .text_size(ui_px(12.))
                .font_weight(if active {
                    FontWeight::SEMIBOLD
                } else {
                    FontWeight::NORMAL
                })
                .text_color(if active { p.text } else { p.muted })
                .when(active, |el| {
                    el.bg(p.raised).border_1().border_color(p.border)
                })
                .cursor_pointer()
                .hover(move |s| if active { s } else { s.text_color(p.text) })
                .child(label)
                .on_click(cx.listener(move |hub, _, _, cx| {
                    on_select(hub, value);
                    cx.notify();
                }))
        }))
}

/// Numeric stepper (`−` value `+` + optional Reset) styled to match T3 Code controls.
#[allow(clippy::too_many_arguments)]
pub(super) fn stepper_control(
    id_prefix: &'static str,
    value_label: String,
    can_dec: bool,
    can_inc: bool,
    can_reset: bool,
    p: Palette,
    cx: &Context<Hub>,
    on_dec: impl Fn(&mut Hub) + 'static,
    on_inc: impl Fn(&mut Hub) + 'static,
    on_reset: impl Fn(&mut Hub) + 'static,
) -> Div {
    div()
        .flex()
        .flex_wrap()
        .items_center()
        .gap_1p5()
        .child(stepper_btn(
            (id_prefix, 0usize),
            "−",
            can_dec,
            p,
            cx,
            on_dec,
        ))
        .child(
            div()
                .min_w(ui_px(58.))
                .px_1p5()
                .text_center()
                .font_family(crate::theme::mono_font())
                .text_size(ui_px(12.))
                .text_color(p.text)
                .child(value_label),
        )
        .child(stepper_btn(
            (id_prefix, 1usize),
            "+",
            can_inc,
            p,
            cx,
            on_inc,
        ))
        .when(can_reset, |el| {
            el.child(
                div()
                    .id((id_prefix, 2usize))
                    .size(ui_px(26.))
                    .rounded_md()
                    .flex()
                    .items_center()
                    .justify_center()
                    .cursor_pointer()
                    .hover(move |s| s.bg(p.raised))
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Reset to default").build(w, cx)
                    })
                    .child(icon_sized("rotate_ccw", p.dim, 13.))
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        on_reset(hub);
                        cx.notify();
                    })),
            )
        })
}

fn stepper_btn(
    id: impl Into<ElementId>,
    label: &'static str,
    enabled: bool,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .w(ui_px(26.))
        .h(ui_px(26.))
        .flex()
        .items_center()
        .justify_center()
        .rounded_md()
        .bg(p.bg)
        .border_1()
        .border_color(p.border)
        .text_size(ui_px(13.))
        .text_color(p.text)
        .when(!enabled, |el| el.opacity(0.4))
        .when(enabled, |el| {
            el.cursor_pointer()
                .hover(move |s| s.bg(p.raised).border_color(p.outline))
                .on_click(cx.listener(move |hub, _, _, cx| {
                    on_click(hub);
                    cx.notify();
                }))
        })
        .child(label)
}

/// Secondary outlined button for settings rows.
pub(super) fn outline_btn(
    id: impl Into<ElementId>,
    glyph: Option<&'static str>,
    label: &'static str,
    enabled: bool,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .flex()
        .items_center()
        .gap_1p5()
        .h(ui_px(28.))
        .px_2p5()
        .rounded_md()
        .bg(p.bg)
        .border_1()
        .border_color(p.border)
        .text_size(ui_px(12.))
        .font_weight(FontWeight::MEDIUM)
        .text_color(p.text)
        .when(!enabled, |el| el.opacity(0.45))
        .when(enabled, |el| {
            el.cursor_pointer()
                .hover(move |s| s.bg(p.raised).border_color(p.outline))
                .on_click(cx.listener(move |hub, _, w, cx| {
                    on_click(hub, w, cx);
                    cx.notify();
                }))
        })
        .when_some(glyph, |el, g| el.child(icon_sized(g, p.muted, 13.)))
        .child(label)
}

/// Subtle `<kbd>` keycap badge matching T3 Code's `Kbd`.
pub(super) fn kbd_cap(label: impl Into<String>, p: Palette) -> Div {
    div()
        .px_1p5()
        .py(ui_px(1.))
        .rounded_sm()
        .border_1()
        .border_color(p.border)
        .bg(p.bg)
        .font_family(crate::theme::mono_font())
        .text_size(ui_px(11.))
        .text_color(p.dim)
        .child(label.into())
}
