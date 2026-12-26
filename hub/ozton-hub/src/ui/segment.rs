//! Segmented control primitives for mutually exclusive choices.

use gpui::{prelude::*, *};
use gpui_component::{
    button::{Toggle, ToggleGroup, ToggleVariants as _},
    Disableable as _, Sizable as _, Size,
};

use crate::theme::{ui_px, Palette};

/// Container pill holding 2+ [`segment`] radio options.
///
/// Kept as a `Div` because callers pass it to `Form::container` and return `Div`.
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

/// A Kit toggle used as an option in a segmented row.
pub(crate) fn segment(id: impl Into<ElementId>, selected: bool, enabled: bool) -> Toggle {
    Toggle::new(id)
        .checked(selected)
        .disabled(!enabled)
        .with_size(Size::Small)
        .min_w_0()
}

pub(crate) fn segmented_choices<V: 'static, T: Copy + PartialEq + 'static>(
    id_prefix: &'static str,
    options: &[(T, &'static str)],
    current: T,
    p: Palette,
    cx: &Context<V>,
    on_select: impl Fn(&mut V, T) + Copy + 'static,
) -> ToggleGroup {
    let values: Vec<T> = options.iter().map(|&(value, _)| value).collect();
    ToggleGroup::new(id_prefix)
        .segmented()
        .single()
        .outline()
        .with_size(Size::Medium)
        .children(options.iter().enumerate().map(|(idx, &(value, label))| {
            let selected = value == current;
            Toggle::new((id_prefix, idx))
                .checked(selected)
                .label(label)
                .text_size(ui_px(12.))
                .line_height(ui_px(16.))
                .font_weight(FontWeight::MEDIUM)
                .border_color(p.border)
                .bg(if selected { p.raised } else { p.bg })
                .text_color(if selected { p.text } else { p.muted })
        }))
        .on_click(cx.listener(move |view, states: &Vec<bool>, _, cx| {
            if let Some(idx) = states.iter().position(|&on| on) {
                if let Some(&value) = values.get(idx) {
                    if value != current {
                        on_select(view, value);
                        cx.notify();
                    }
                }
            }
        }))
}
