//! Unified browser-style tab bar and tab items for Field sessions and Behavior profiles.

use gpui::{prelude::*, *};

use super::{icons::icon_sized, interactive, tooltip::tooltip};
use crate::theme::{ui_px, Palette};

pub(crate) const DEFAULT_TAB_BAR_HEIGHT: f32 = 38.;

/// Horizontal scrollable tab bar with consistent chrome and optional trailing actions.
#[derive(IntoElement)]
pub(crate) struct TabBar {
    id: ElementId,
    p: Palette,
    height: f32,
    bg: Option<Rgba>,
    scroll: Option<ScrollHandle>,
    tabs: Vec<AnyElement>,
    trailing: Vec<AnyElement>,
}

impl TabBar {
    pub(crate) fn new(id: impl Into<ElementId>, p: Palette) -> Self {
        Self {
            id: id.into(),
            p,
            height: DEFAULT_TAB_BAR_HEIGHT,
            bg: None,
            scroll: None,
            tabs: Vec::new(),
            trailing: Vec::new(),
        }
    }

    pub(crate) fn height(mut self, height_px: f32) -> Self {
        self.height = height_px;
        self
    }

    pub(crate) fn bg(mut self, color: Rgba) -> Self {
        self.bg = Some(color);
        self
    }

    pub(crate) fn scroll_handle(mut self, handle: &ScrollHandle) -> Self {
        self.scroll = Some(handle.clone());
        self
    }

    pub(crate) fn tab(mut self, item: impl IntoElement) -> Self {
        self.tabs.push(item.into_any_element());
        self
    }

    pub(crate) fn tabs(mut self, items: impl IntoIterator<Item = impl IntoElement>) -> Self {
        self.tabs
            .extend(items.into_iter().map(IntoElement::into_any_element));
        self
    }

    pub(crate) fn trailing(mut self, action: impl IntoElement) -> Self {
        self.trailing.push(action.into_any_element());
        self
    }

    pub(crate) fn into_div(self) -> Div {
        let p = self.p;
        let bg = self.bg.unwrap_or(p.bg);
        let mut strip = div()
            .id(self.id)
            .flex()
            .flex_1()
            .min_w_0()
            .h_full()
            .overflow_x_scroll()
            .children(self.tabs);
        if let Some(scroll) = &self.scroll {
            strip = strip.track_scroll(scroll);
        }

        div()
            .flex()
            .flex_none()
            .items_center()
            .h(ui_px(self.height))
            .bg(bg)
            .border_b_1()
            .border_color(p.border)
            .pr_2()
            .child(strip)
            .when(!self.trailing.is_empty(), |el| {
                el.child(
                    div()
                        .flex()
                        .flex_none()
                        .items_center()
                        .gap_1()
                        .pl_1()
                        .children(self.trailing),
                )
            })
    }
}

impl RenderOnce for TabBar {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

/// Individual browser-style tab item with a 2px active bottom accent underline,
/// icon, truncated label, optional tooltip, and optional close control.
pub(crate) struct TabItem {
    id: ElementId,
    label: SharedString,
    active: bool,
    p: Palette,
    height: f32,
    icon: Option<(&'static str, Option<Rgba>)>,
    max_label_width: f32,
    tooltip: Option<SharedString>,
    close_button: Option<AnyElement>,
}

impl TabItem {
    pub(crate) fn new(
        id: impl Into<ElementId>,
        label: impl Into<SharedString>,
        active: bool,
        p: Palette,
    ) -> Self {
        Self {
            id: id.into(),
            label: label.into(),
            active,
            p,
            height: DEFAULT_TAB_BAR_HEIGHT,
            icon: None,
            max_label_width: 184.,
            tooltip: None,
            close_button: None,
        }
    }

    pub(crate) fn height(mut self, height_px: f32) -> Self {
        self.height = height_px;
        self
    }

    pub(crate) fn icon(mut self, glyph: &'static str) -> Self {
        self.icon = Some((glyph, None));
        self
    }

    pub(crate) fn icon_colored(mut self, glyph: &'static str, color: Rgba) -> Self {
        self.icon = Some((glyph, Some(color)));
        self
    }

    pub(crate) fn max_label_width(mut self, width_px: f32) -> Self {
        self.max_label_width = width_px;
        self
    }

    pub(crate) fn tooltip(mut self, text: impl Into<SharedString>) -> Self {
        self.tooltip = Some(text.into());
        self
    }

    pub(crate) fn close_button(mut self, button: impl IntoElement) -> Self {
        self.close_button = Some(button.into_any_element());
        self
    }

    /// Materialize the `Stateful<Div>` so callers can attach click, double-click, or right-click handlers.
    pub(crate) fn into_div(self) -> Stateful<Div> {
        let p = self.p;
        let active = self.active;
        let has_close = self.close_button.is_some();
        let label = div()
            .min_w_0()
            .max_w(ui_px(self.max_label_width))
            .truncate()
            .text_size(ui_px(12.5))
            .font_weight(if active {
                FontWeight::MEDIUM
            } else {
                FontWeight::NORMAL
            })
            .child(self.label);

        let mut el = interactive(div().id(self.id), p)
            .role(Role::Tab)
            .aria_selected(active)
            .flex()
            .flex_none()
            .items_center()
            .gap_2()
            .h(ui_px(self.height))
            .pl_3()
            .pr(if has_close { ui_px(6.) } else { ui_px(12.) })
            .border_b_2()
            .border_color(if active { p.accent } else { rgba(0) })
            .when_else(
                active,
                |el| el.bg(p.panel).text_color(p.text),
                |el| {
                    el.text_color(p.muted)
                        .hover(move |s| s.bg(p.raised).text_color(p.text))
                },
            );

        if let Some(tip) = self.tooltip {
            el = el.tooltip(tooltip(tip));
        }
        if let Some((glyph, color)) = self.icon {
            let fg = color.unwrap_or(if active { p.accent } else { p.dim });
            el = el.child(icon_sized(glyph, fg, 14.));
        }
        el = el.child(label);
        if let Some(close) = self.close_button {
            el = el.child(close);
        }
        el
    }
}

#[cfg(test)]
mod tests {
    use super::DEFAULT_TAB_BAR_HEIGHT;

    #[test]
    fn tab_bar_default_height_stays_compact() {
        assert!((32.0..=40.0).contains(&DEFAULT_TAB_BAR_HEIGHT));
    }
}
