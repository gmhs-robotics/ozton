//! Compact VS Code-style status bar primitives (~26-28px height, left/center/right sections).

use gpui::{prelude::*, *};

use super::{
    icons::icon_sized,
    interactive,
    tooltip::{tooltip, tooltip_with_kbd},
};
use crate::theme::{ui_px, Palette};

pub(crate) const STATUS_BAR_HEIGHT: f32 = 26.;

/// Compact bottom status bar with left, flexible center, and right sections.
#[derive(IntoElement)]
pub(crate) struct StatusBar {
    p: Palette,
    height: f32,
    left: Vec<AnyElement>,
    center: Option<AnyElement>,
    right: Vec<AnyElement>,
}

impl StatusBar {
    pub(crate) fn new(p: Palette) -> Self {
        Self {
            p,
            height: STATUS_BAR_HEIGHT,
            left: Vec::new(),
            center: None,
            right: Vec::new(),
        }
    }

    pub(crate) fn height(mut self, height_px: f32) -> Self {
        self.height = height_px;
        self
    }

    pub(crate) fn left(mut self, item: impl IntoElement) -> Self {
        self.left.push(item.into_any_element());
        self
    }

    pub(crate) fn left_children(
        mut self,
        items: impl IntoIterator<Item = impl IntoElement>,
    ) -> Self {
        self.left
            .extend(items.into_iter().map(IntoElement::into_any_element));
        self
    }

    pub(crate) fn center(mut self, item: impl IntoElement) -> Self {
        self.center = Some(item.into_any_element());
        self
    }

    pub(crate) fn right(mut self, item: impl IntoElement) -> Self {
        self.right.push(item.into_any_element());
        self
    }

    pub(crate) fn right_children(
        mut self,
        items: impl IntoIterator<Item = impl IntoElement>,
    ) -> Self {
        self.right
            .extend(items.into_iter().map(IntoElement::into_any_element));
        self
    }

    pub(crate) fn into_div(self) -> Div {
        let p = self.p;
        div()
            .h(ui_px(self.height))
            .flex_none()
            .bg(p.panel)
            .border_t_1()
            .border_color(p.border)
            .px_2()
            .flex()
            .items_center()
            .gap_1()
            .text_size(ui_px(11.5))
            .line_height(ui_px(16.))
            .text_color(p.muted)
            .child(
                div()
                    .flex()
                    .flex_none()
                    .items_center()
                    .gap_1()
                    .children(self.left),
            )
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .items_center()
                    .gap_2()
                    .children(self.center),
            )
            .child(
                div()
                    .flex()
                    .flex_none()
                    .items_center()
                    .gap_1()
                    .children(self.right),
            )
    }
}

impl RenderOnce for StatusBar {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

/// Compact interactive status bar item with crisp hover state and optional badge/tooltip.
pub(crate) struct StatusItem {
    id: ElementId,
    p: Palette,
    icon: Option<(&'static str, Rgba)>,
    label: Option<SharedString>,
    text_color: Option<Rgba>,
    active: bool,
    tooltip: Option<SharedString>,
    shortcut: Option<SharedString>,
    trailing: Vec<AnyElement>,
}

impl StatusItem {
    pub(crate) fn new(id: impl Into<ElementId>, p: Palette) -> Self {
        Self {
            id: id.into(),
            p,
            icon: None,
            label: None,
            text_color: None,
            active: false,
            tooltip: None,
            shortcut: None,
            trailing: Vec::new(),
        }
    }

    pub(crate) fn icon(mut self, glyph: &'static str, color: Rgba) -> Self {
        self.icon = Some((glyph, color));
        self
    }

    pub(crate) fn label(mut self, label: impl Into<SharedString>) -> Self {
        self.label = Some(label.into());
        self
    }

    pub(crate) fn text_color(mut self, color: Rgba) -> Self {
        self.text_color = Some(color);
        self
    }

    pub(crate) fn active(mut self, active: bool) -> Self {
        self.active = active;
        self
    }

    pub(crate) fn tooltip(mut self, tip: impl Into<SharedString>) -> Self {
        self.tooltip = Some(tip.into());
        self
    }

    pub(crate) fn tooltip_with_kbd(
        mut self,
        tip: impl Into<SharedString>,
        shortcut: impl Into<SharedString>,
    ) -> Self {
        self.tooltip = Some(tip.into());
        self.shortcut = Some(shortcut.into());
        self
    }

    pub(crate) fn child(mut self, el: impl IntoElement) -> Self {
        self.trailing.push(el.into_any_element());
        self
    }

    pub(crate) fn into_div(self) -> Stateful<Div> {
        let p = self.p;
        let fg = self
            .text_color
            .unwrap_or(if self.active { p.text } else { p.muted });

        let mut el = interactive(div().id(self.id), p)
            .role(Role::Button)
            .flex()
            .flex_none()
            .items_center()
            .gap_1p5()
            .h(ui_px(22.))
            .px_1p5()
            .rounded_sm()
            .text_size(ui_px(11.5))
            .line_height(ui_px(15.))
            .font_weight(FontWeight::MEDIUM)
            .text_color(fg)
            .when(self.active, |el| el.bg(p.raised))
            .hover(move |s| s.bg(p.raised).text_color(p.text));

        if let Some(tip) = self.tooltip {
            if let Some(shortcut) = self.shortcut {
                el = el.tooltip(tooltip_with_kbd(tip, shortcut, p));
            } else {
                el = el.tooltip(tooltip(tip));
            }
        }
        if let Some((glyph, color)) = self.icon {
            el = el.child(icon_sized(glyph, color, 13.));
        }
        if let Some(label) = self.label {
            el = el.child(label);
        }
        if !self.trailing.is_empty() {
            el = el.children(self.trailing);
        }
        el
    }
}

/// Crisp 1px vertical separator for [`StatusBar`].
pub(crate) fn status_separator(p: Palette) -> Div {
    div().mx_1().w_px().h(ui_px(14.)).flex_none().bg(p.border)
}

#[cfg(test)]
mod tests {
    use super::STATUS_BAR_HEIGHT;

    #[test]
    fn status_bar_stays_compact() {
        assert!((24.0..=28.0).contains(&STATUS_BAR_HEIGHT));
    }
}
