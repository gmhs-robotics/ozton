//! Settings-specific helpers delegating core layout and controls to [`crate::ui`].

use gpui::{prelude::*, *};

pub(super) use crate::ui::{kbd_cap, section_block, segmented_choices, setting_row, toggle_switch};
use crate::{
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{icons::icon_sized, Button},
};

/// Numeric stepper (`−` value `+` + optional Reset) for Settings rows.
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
                Button::Quiet
                    .component((id_prefix, 2usize), true, p)
                    .w(ui_px(32.))
                    .px_0()
                    .accessibility_label("Reset to default")
                    .tooltip("Reset to default")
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
) -> gpui_component::button::Button {
    Button::Secondary
        .component(id, enabled, p)
        .w(ui_px(32.))
        .px_0()
        .when(enabled, |el| {
            el.on_click(cx.listener(move |hub, _, _, cx| {
                on_click(hub);
                cx.notify();
            }))
        })
        .label(label)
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
) -> gpui_component::button::Button {
    Button::Secondary
        .component(id, enabled, p)
        .when(enabled, |el| {
            el.on_click(cx.listener(move |hub, _, w, cx| {
                on_click(hub, w, cx);
                cx.notify();
            }))
        })
        .when_some(glyph, |el, g| el.child(icon_sized(g, p.muted, 13.)))
        .child(label)
}

/// File/directory path row with Copy and Open folder actions.
pub(super) fn path_row(
    id_base: &'static str,
    title: &'static str,
    path: std::path::PathBuf,
    open_dir: std::path::PathBuf,
    highlighted: bool,
    p: Palette,
    cx: &Context<Hub>,
) -> AnyElement {
    let display = path.display().to_string();
    let copy_text = display.clone();
    setting_row(
        title,
        display,
        highlighted,
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .child(outline_btn(
                (id_base, 0usize),
                Some("copy"),
                "Copy",
                true,
                p,
                cx,
                move |hub, _, _| {
                    if crate::clipboard::set_text(&copy_text) {
                        hub.model.succeed("Path copied");
                    } else {
                        hub.model.fail("Clipboard unavailable");
                    }
                },
            ))
            .child(outline_btn(
                (id_base, 1usize),
                Some("folder"),
                "Open",
                true,
                p,
                cx,
                move |hub, _, _| {
                    if let Err(err) = std::fs::create_dir_all(&open_dir) {
                        hub.model.fail(err);
                    } else {
                        crate::clipboard::open_folder(&open_dir);
                    }
                },
            )),
        p,
    )
    .into_any_element()
}
