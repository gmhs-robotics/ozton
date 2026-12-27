//! Miniature color-scheme wireframes and gradient theme swatch orbs.
use gpui::{linear_color_stop, linear_gradient, prelude::*, rgb, rgba, *};

use crate::{
    theme::{colors::mix_rgb, ui_px, Palette, ThemeColors},
    ui::icons::icon_sized,
};

/// Miniature window mockup used inside the System / Light / Dark scheme cards.
pub(super) fn scheme_mockup(colors: ThemeColors, is_light: bool) -> Div {
    let bg = rgb(colors.get(ColorKey::Bg));
    let sidebar = rgb(colors.get(ColorKey::Panel));
    let border = rgb(colors.get(ColorKey::Border));
    let pill = rgb(mix_rgb(
        colors.get(ColorKey::Accent),
        colors.get(ColorKey::Panel),
        if is_light { 0.72 } else { 0.74 },
    ));
    let bar = rgb(mix_rgb(
        colors.get(ColorKey::Border),
        colors.get(ColorKey::Dim),
        0.25,
    ));
    let bar_soft = rgb(mix_rgb(
        colors.get(ColorKey::Panel),
        colors.get(ColorKey::Border),
        0.55,
    ));
    let card_bg = rgb(mix_rgb(
        colors.get(ColorKey::Panel),
        colors.get(ColorKey::Raised),
        if is_light { 0.35 } else { 0.6 },
    ));
    let accent = rgb(colors.get(ColorKey::Accent));
    let dot_a = rgb(colors.get(ColorKey::Green));
    let dot_b = rgb(colors.get(ColorKey::Accent));
    let dot_c = rgb(colors.get(ColorKey::Yellow));

    div()
        .relative()
        .flex()
        .w_full()
        .h_full()
        .bg(bg)
        .overflow_hidden()
        .child(
            div()
                .flex()
                .flex_col()
                .gap_1p5()
                .w(relative(0.24))
                .h_full()
                .p_2()
                .bg(sidebar)
                .border_r_1()
                .border_color(border)
                .child(
                    div()
                        .h(px(10.))
                        .w_full()
                        .rounded_sm()
                        .border_1()
                        .border_color(border),
                )
                .child(div().h(px(6.)).w(relative(0.82)).rounded_sm().bg(pill))
                .child(div().h(px(6.)).w(relative(0.68)).rounded_sm().bg(bar_soft))
                .child(div().h(px(6.)).w(relative(0.76)).rounded_sm().bg(bar_soft)),
        )
        .child(
            div()
                .relative()
                .flex()
                .flex_col()
                .flex_1()
                .h_full()
                .p_2()
                .justify_between()
                .child(
                    div()
                        .flex()
                        .flex_col()
                        .gap_1p5()
                        .child(
                            div()
                                .flex()
                                .justify_end()
                                .pr(px(56.))
                                .child(div().h(px(10.)).w(px(46.)).rounded_sm().bg(pill)),
                        )
                        .child(div().h(px(5.)).w(px(86.)).rounded_sm().bg(bar))
                        .child(div().h(px(5.)).w(px(64.)).rounded_sm().bg(bar_soft)),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .h(px(18.))
                        .px_1p5()
                        .rounded(px(5.))
                        .border_1()
                        .border_color(border)
                        .bg(card_bg)
                        .child(div().h(px(4.)).w(relative(0.42)).rounded_sm().bg(bar_soft))
                        .child(div().size(px(8.)).rounded_full().bg(accent)),
                )
                .child(
                    div()
                        .absolute()
                        .top(px(10.))
                        .right(px(8.))
                        .w(px(48.))
                        .p_1p5()
                        .rounded(px(5.))
                        .border_1()
                        .border_color(border)
                        .bg(card_bg)
                        .flex()
                        .flex_col()
                        .gap_1p5()
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_1()
                                .child(div().size(px(4.)).rounded_full().bg(dot_a))
                                .child(div().h(px(3.)).flex_1().rounded_sm().bg(bar)),
                        )
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_1()
                                .child(div().size(px(4.)).rounded_full().bg(dot_b))
                                .child(div().h(px(3.)).flex_1().rounded_sm().bg(bar_soft)),
                        )
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_1()
                                .child(div().size(px(4.)).rounded_full().bg(dot_c))
                                .child(div().h(px(3.)).flex_1().rounded_sm().bg(bar_soft)),
                        ),
                ),
        )
}

/// Split System mockup (light on left half, dark on right half).
pub(super) fn system_mockup(light: ThemeColors, dark: ThemeColors) -> Div {
    div()
        .relative()
        .w_full()
        .h_full()
        .overflow_hidden()
        .child(scheme_mockup(dark, false))
        .child(
            div()
                .absolute()
                .top_0()
                .bottom_0()
                .left_0()
                .w(relative(0.5))
                .overflow_hidden()
                .child(
                    div()
                        .w(relative(2.0))
                        .h_full()
                        .child(scheme_mockup(light, true)),
                ),
        )
}

/// Circular gradient swatch orb with optional sun/moon badge and caption.
pub(super) fn swatch_orb(
    colors: ThemeColors,
    is_light: bool,
    selected: bool,
    badge: Option<&'static str>,
    caption: Option<(&str, Option<&str>)>,
    p: Palette,
) -> Div {
    let (hi, lo) = colors.swatch_stops(is_light);
    let ring = if selected { p.accent } else { p.border };
    let orb = div()
        .relative()
        .size(px(46.))
        .rounded_full()
        .bg(linear_gradient(
            135.,
            linear_color_stop(hi, 0.0),
            linear_color_stop(lo, 1.0),
        ))
        .border(px(if selected { 2. } else { 1. }))
        .border_color(ring)
        .when_some(badge, |el, glyph| {
            el.child(
                div()
                    .absolute()
                    .right(px(-3.))
                    .bottom(px(-2.))
                    .size(px(18.))
                    .flex()
                    .items_center()
                    .justify_center()
                    .rounded_full()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .child(icon_sized(glyph, p.text, 10.)),
            )
        });

    let mut col = div().flex().flex_col().items_center().gap_1p5().child(orb);
    if let Some((label, extra)) = caption {
        let mut row = div()
            .flex()
            .items_center()
            .gap_1()
            .text_size(ui_px(11.))
            .text_color(p.muted)
            .child(label.to_owned());
        if let Some(pill) = extra {
            row = row.child(
                div()
                    .px_1()
                    .py(px(0.5))
                    .rounded_sm()
                    .bg(if p.is_light {
                        rgba(0x00000012)
                    } else {
                        rgba(0xFFFFFF18)
                    })
                    .text_size(ui_px(10.))
                    .text_color(p.dim)
                    .child(pill.to_owned()),
            );
        }
        col = col.child(row);
    }
    col
}

use crate::theme::colors::ColorKey;
