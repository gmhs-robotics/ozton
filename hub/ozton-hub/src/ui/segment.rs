//! Segmented control primitives for mutually exclusive choices.

use gpui::{prelude::*, *};
use gpui_component::{
    button::{Toggle, ToggleGroup, ToggleVariants as _},
    Sizable as _, Size,
};

use super::{interactive, toggled};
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

/// Individual radio segment inside [`segments`] or [`SegmentedControl`].
///
/// Kept as a `Stateful<Div>` because callers rely on `Form::press`, GPUI `.tooltip`,
/// and `StatefulInteractiveElement::on_click`.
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

/// Builder wrapper around [`segments`] + [`segment`].
#[derive(IntoElement)]
pub(crate) struct SegmentedControl {
    p: Palette,
    items: Vec<AnyElement>,
}

impl SegmentedControl {
    pub(crate) fn new(p: Palette) -> Self {
        Self {
            p,
            items: Vec::new(),
        }
    }

    pub(crate) fn child(mut self, item: impl IntoElement) -> Self {
        self.items.push(item.into_any_element());
        self
    }

    pub(crate) fn children(mut self, items: impl IntoIterator<Item = impl IntoElement>) -> Self {
        self.items
            .extend(items.into_iter().map(IntoElement::into_any_element));
        self
    }

    pub(crate) fn into_div(self) -> Div {
        segments(self.p).children(self.items)
    }
}

impl RenderOnce for SegmentedControl {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

/// Compact segmented picker for 2–4 short options bound to a view `V`,
/// backed by `gpui_component::button::ToggleGroup`.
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
