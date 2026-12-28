//! Wrapping preset selector shared by controller and mouse settings.
use gpui_base::A11yDisabledExt as _;

use super::*;
use crate::ui::interactive;

pub(super) fn preset_choices<T: Copy + PartialEq + 'static>(
    id: &'static str,
    options: &[(T, &'static str)],
    current: T,
    p: Palette,
    cx: &Context<Hub>,
    apply: impl Fn(&mut Hub, T) + Copy + 'static,
) -> Div {
    div()
        .flex()
        .flex_wrap()
        .gap_1()
        .children(
            options
                .iter()
                .copied()
                .enumerate()
                .map(|(idx, (layout, name))| {
                    let selected = current == layout;
                    interactive(div().id((id, idx)), p)
                        .role(Role::Button)
                        .aria_label(name)
                        .aria_selected(selected)
                        .flex()
                        .items_center()
                        .justify_center()
                        .flex_grow(1.)
                        .h(ui_px(34.))
                        .px_2()
                        .rounded_md()
                        .text_size(ui_px(13.))
                        .font_weight(FontWeight::MEDIUM)
                        .when_else(
                            selected,
                            |el| el.bg(p.accent).text_color(p.on_action),
                            |el| {
                                el.bg(p.raised)
                                    .text_color(p.muted)
                                    .hover(move |s| s.bg(p.border).text_color(p.text))
                            },
                        )
                        .child(name)
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            apply(hub, layout);
                            hub.model.persist_preferences();
                            cx.notify();
                        }))
                        .a11y_disabled(false)
                }),
        )
}
