//! Seamless bordered button group with rounded outer corners, flat inner edges,
//! and crisp 1px vertical separators between adjacent controls.

use gpui::{prelude::*, *};

use super::button::{Button, ButtonSize};
use crate::theme::Palette;

/// Number of 1px vertical separators placed between `item_count` adjacent buttons.
pub(crate) const fn separator_count(item_count: usize) -> usize {
    item_count.saturating_sub(1)
}

/// Joins adjacent buttons into one bordered container with rounded outer corners only,
/// flat inner edges, and 1px vertical separators between items.
#[derive(IntoElement)]
pub(crate) struct ButtonGroup {
    p: Palette,
    items: Vec<AnyElement>,
    active: bool,
    bg: Option<Rgba>,
}

impl ButtonGroup {
    pub(crate) fn new(p: Palette) -> Self {
        Self {
            p,
            items: Vec::new(),
            active: false,
            bg: None,
        }
    }

    /// Highlight the container border/fill when an attached popover or mode is active.
    pub(crate) fn active(mut self, active: bool) -> Self {
        self.active = active;
        self
    }

    /// Override the container background fill.
    pub(crate) fn bg(mut self, color: Rgba) -> Self {
        self.bg = Some(color);
        self
    }

    /// Append a button or element to the group.
    pub(crate) fn child(mut self, item: impl IntoElement) -> Self {
        self.items.push(item.into_any_element());
        self
    }

    /// Append several buttons or elements to the group.
    pub(crate) fn children(mut self, items: impl IntoIterator<Item = impl IntoElement>) -> Self {
        self.items
            .extend(items.into_iter().map(IntoElement::into_any_element));
        self
    }

    /// Convenience helper to construct a flat-edged button styled for placement inside a `ButtonGroup`.
    pub(crate) fn item(
        variant: Button,
        id: impl Into<ElementId>,
        enabled: bool,
        p: Palette,
    ) -> Stateful<Div> {
        variant.render_joined(id, ButtonSize::Sm, enabled, p)
    }

    /// Convenience helper with explicit [`ButtonSize`] for placement inside a `ButtonGroup`.
    pub(crate) fn item_sized(
        variant: Button,
        id: impl Into<ElementId>,
        size: ButtonSize,
        enabled: bool,
        p: Palette,
    ) -> Stateful<Div> {
        variant.render_joined(id, size, enabled, p)
    }

    pub(crate) fn into_div(self) -> Div {
        let p = self.p;
        let fill = self
            .bg
            .unwrap_or(if self.active { p.raised } else { p.panel });
        let border = if self.active { p.outline } else { p.border };
        let mut container = div()
            .flex()
            .flex_none()
            .items_center()
            .overflow_hidden()
            .rounded_md()
            .border_1()
            .border_color(border)
            .bg(fill);

        for (idx, item) in self.items.into_iter().enumerate() {
            if idx > 0 {
                container = container.child(div().w_px().self_stretch().flex_none().bg(p.border));
            }
            container = container.child(item);
        }
        container
    }
}

impl RenderOnce for ButtonGroup {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

#[cfg(test)]
mod tests {
    use super::separator_count;

    #[test]
    fn inserts_one_separator_between_each_adjacent_pair() {
        assert_eq!(separator_count(0), 0);
        assert_eq!(separator_count(1), 0);
        assert_eq!(separator_count(2), 1);
        assert_eq!(separator_count(3), 2);
    }
}
