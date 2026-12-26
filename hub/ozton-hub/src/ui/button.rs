//! Button variants, sizing, contrast guarantees, and zero-cost fluent builder.

use gpui::{prelude::*, *};
use gpui_component::{
    button::{Button as KitButton, ButtonVariants},
    Disableable as _, Sizable as _, Size,
};

use super::{
    icons::icon_sized,
    interactive,
    tooltip::{tooltip, tooltip_with_kbd},
};
use crate::theme::{ui_px, Palette};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Button {
    Primary,
    Secondary,
    Quiet,
    Selected,
    Destructive,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum ButtonSize {
    /// 24px compact utility button (status bar, dense toolbars).
    Xs,
    /// 28px secondary/header button.
    Sm,
    /// 32px standard button (default).
    #[default]
    Md,
    /// 32×32 square icon-only button.
    Icon,
    /// 26×26 compact square icon-only button.
    IconSm,
}

impl ButtonSize {
    pub(crate) const fn height_px(self) -> f32 {
        match self {
            Self::Xs => 24.,
            Self::Sm => 28.,
            Self::Md | Self::Icon => 32.,
            Self::IconSm => 26.,
        }
    }

    pub(crate) const fn text_px(self) -> f32 {
        match self {
            Self::Xs => 11.5,
            Self::Sm | Self::IconSm => 12.,
            Self::Md | Self::Icon => 13.,
        }
    }

    pub(crate) const fn icon_px(self) -> f32 {
        match self {
            Self::Xs | Self::IconSm => 13.,
            Self::Sm => 14.,
            Self::Md | Self::Icon => 15.,
        }
    }

    pub(crate) const fn is_square(self) -> bool {
        matches!(self, Self::Icon | Self::IconSm)
    }
}

#[derive(Debug, PartialEq)]
struct Colors {
    fill: Rgba,
    label: Rgba,
    border: Rgba,
}

impl Button {
    fn colors(self, p: Palette, enabled: bool) -> Colors {
        let clear = rgba(0);
        let (fill, label, border) = match self {
            Self::Quiet => (clear, if enabled { p.muted } else { p.dim }, clear),
            _ if !enabled => (p.panel, p.muted, p.border),
            Self::Primary => (p.accent, p.on_action, p.accent),
            Self::Secondary => (p.raised, p.text, p.border),
            Self::Selected => (p.panel.blend(p.accent.opacity(0.12)), p.text, p.accent),
            Self::Destructive => (p.danger, p.on_danger, p.danger),
        };
        Colors {
            fill,
            label,
            border,
        }
    }

    pub(crate) fn component(
        self,
        id: impl Into<ElementId>,
        enabled: bool,
        p: Palette,
    ) -> KitButton {
        self.component_sized(id, ButtonSize::Md, enabled, p)
    }

    pub(crate) fn component_sized(
        self,
        id: impl Into<ElementId>,
        size: ButtonSize,
        enabled: bool,
        p: Palette,
    ) -> KitButton {
        let kit_size = match size {
            ButtonSize::Xs | ButtonSize::Sm | ButtonSize::IconSm => Size::Small,
            ButtonSize::Md | ButtonSize::Icon => Size::Medium,
        };
        let button = KitButton::new(id)
            .with_size(kit_size)
            .h(ui_px(size.height_px()))
            .when(size.is_square(), |button| {
                button.w(ui_px(size.height_px())).px_0()
            })
            .rounded_md()
            .disabled(!enabled);
        let button = match self {
            Self::Primary => button.primary(),
            Self::Secondary => button.secondary(),
            Self::Quiet => button.ghost(),
            Self::Selected => button.secondary().toggled(true).border_color(p.accent),
            Self::Destructive => button.danger(),
        };
        button.when(!enabled, |button| {
            let colors = self.colors(p, false);
            button
                .bg(colors.fill)
                .text_color(colors.label)
                .border_color(colors.border)
                .when(self != Self::Quiet, |button| button.border_dashed())
        })
    }

    /// Start a fluent builder for this button variant.
    pub(crate) fn builder(self, id: impl Into<ElementId>, p: Palette) -> ButtonBuilder {
        ButtonBuilder {
            id: id.into(),
            variant: self,
            size: ButtonSize::Md,
            enabled: true,
            p,
            label: None,
            left_icon: None,
            right_icon: None,
            tooltip: None,
            shortcut: None,
            aria_label: None,
            aria_selected: None,
            role: Role::Button,
            joined: false,
        }
    }

    /// Render a standard-sized `Stateful<Div>` button shell ready for children and handlers.
    pub(crate) fn render(
        self,
        id: impl Into<ElementId>,
        enabled: bool,
        p: Palette,
    ) -> Stateful<Div> {
        self.render_sized(id, ButtonSize::Md, enabled, p)
    }

    /// Render a sized `Stateful<Div>` button shell ready for children and handlers.
    pub(crate) fn render_sized(
        self,
        id: impl Into<ElementId>,
        size: ButtonSize,
        enabled: bool,
        p: Palette,
    ) -> Stateful<Div> {
        self.render_inner(id, size, enabled, false, p)
    }

    /// Render a borderless, flat-edged button shell for seamless placement inside [`super::ButtonGroup`].
    pub(crate) fn render_joined(
        self,
        id: impl Into<ElementId>,
        size: ButtonSize,
        enabled: bool,
        p: Palette,
    ) -> Stateful<Div> {
        self.render_inner(id, size, enabled, true, p)
    }

    fn render_inner(
        self,
        id: impl Into<ElementId>,
        size: ButtonSize,
        enabled: bool,
        joined: bool,
        p: Palette,
    ) -> Stateful<Div> {
        let Colors {
            fill,
            label,
            border,
        } = self.colors(p, enabled);
        let prominent = matches!(self, Self::Primary | Self::Destructive);
        let blend = if prominent { rgb(0x121317) } else { label };
        let h = size.height_px();
        let text_px = size.text_px();

        let mut el = div()
            .id(id)
            .role(Role::Button)
            .flex()
            .flex_none()
            .items_center()
            .justify_center()
            .gap_1p5()
            .min_h(ui_px(h))
            .bg(fill)
            .text_size(ui_px(text_px))
            .line_height(ui_px((text_px + 4.).max(16.)))
            .font_weight(if prominent {
                FontWeight::SEMIBOLD
            } else {
                FontWeight::MEDIUM
            })
            .text_color(label);

        if size.is_square() {
            el = el.w(ui_px(h)).px_0();
        } else {
            el = el.px(ui_px(match size {
                ButtonSize::Xs => 6.,
                ButtonSize::Sm => 8.,
                _ => 8.,
            }));
        }

        if joined {
            el = el.rounded_none();
        } else {
            el = el
                .rounded_md()
                .border_1()
                .border_color(border)
                .when(!enabled && self != Self::Quiet, |el| el.border_dashed());
        }

        el.when(enabled, |el| {
            interactive(el, p)
                .when(prominent, |el| {
                    el.focus_visible(move |s| {
                        s.shadow(vec![BoxShadow::new(px(0.), px(0.), label.into())
                            .spread_radius(px(2.))
                            .inset()])
                    })
                })
                .hover(move |s| match self {
                    Self::Quiet => s.bg(p.raised).text_color(p.text),
                    Self::Secondary if !joined => s
                        .bg(fill.blend(blend.opacity(0.08)))
                        .border_color(p.outline),
                    _ => s.bg(fill.blend(blend.opacity(0.08))),
                })
                .active(move |s| {
                    s.bg(match self {
                        Self::Quiet => p.raised.blend(p.text.opacity(0.08)),
                        Self::Destructive => p.danger_pressed,
                        _ => fill.blend(blend.opacity(0.14)),
                    })
                })
        })
    }
}

/// Zero-cost fluent builder for [`Button`].
///
/// Call `.into_div()` to attach GPUI view listeners (`cx.listener(...)`) or extra styling,
/// or pass directly as an `IntoElement`.
#[derive(IntoElement)]
pub(crate) struct ButtonBuilder {
    id: ElementId,
    variant: Button,
    size: ButtonSize,
    enabled: bool,
    p: Palette,
    label: Option<SharedString>,
    left_icon: Option<(&'static str, Option<Rgba>)>,
    right_icon: Option<(&'static str, Option<Rgba>)>,
    tooltip: Option<SharedString>,
    shortcut: Option<SharedString>,
    aria_label: Option<&'static str>,
    aria_selected: Option<bool>,
    role: Role,
    joined: bool,
}

impl ButtonBuilder {
    pub(crate) fn size(mut self, size: ButtonSize) -> Self {
        self.size = size;
        self
    }

    pub(crate) fn enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        self
    }

    pub(crate) fn disabled(mut self, disabled: bool) -> Self {
        self.enabled = !disabled;
        self
    }

    pub(crate) fn label(mut self, label: impl Into<SharedString>) -> Self {
        self.label = Some(label.into());
        self
    }

    pub(crate) fn left_icon(mut self, glyph: &'static str) -> Self {
        self.left_icon = Some((glyph, None));
        self
    }

    pub(crate) fn left_icon_colored(mut self, glyph: &'static str, color: Rgba) -> Self {
        self.left_icon = Some((glyph, Some(color)));
        self
    }

    pub(crate) fn right_icon(mut self, glyph: &'static str) -> Self {
        self.right_icon = Some((glyph, None));
        self
    }

    pub(crate) fn right_icon_colored(mut self, glyph: &'static str, color: Rgba) -> Self {
        self.right_icon = Some((glyph, Some(color)));
        self
    }

    pub(crate) fn tooltip(mut self, label: impl Into<SharedString>) -> Self {
        self.tooltip = Some(label.into());
        self
    }

    pub(crate) fn tooltip_with_kbd(
        mut self,
        label: impl Into<SharedString>,
        shortcut: impl Into<SharedString>,
    ) -> Self {
        self.tooltip = Some(label.into());
        self.shortcut = Some(shortcut.into());
        self
    }

    pub(crate) fn aria_label(mut self, label: &'static str) -> Self {
        self.aria_label = Some(label);
        self
    }

    pub(crate) fn aria_selected(mut self, selected: bool) -> Self {
        self.aria_selected = Some(selected);
        self
    }

    pub(crate) fn role(mut self, role: Role) -> Self {
        self.role = role;
        self
    }

    /// Omit outer border and corner rounding for seamless inclusion inside a [`super::ButtonGroup`].
    pub(crate) fn joined(mut self) -> Self {
        self.joined = true;
        self
    }

    /// Materialize the `Stateful<Div>` so callers can attach `.on_click(cx.listener(...))` or layout modifiers.
    pub(crate) fn into_div(self) -> Stateful<Div> {
        let colors = self.variant.colors(self.p, self.enabled);
        let icon_px = self.size.icon_px();
        let default_icon_color = if !self.enabled {
            self.p.dim
        } else if matches!(self.variant, Button::Primary | Button::Destructive) {
            colors.label
        } else {
            self.p.muted
        };

        let mut el = self
            .variant
            .render_inner(self.id, self.size, self.enabled, self.joined, self.p)
            .role(self.role);

        if let Some(aria_label) = self.aria_label {
            el = el.aria_label(aria_label);
        }
        if let Some(selected) = self.aria_selected {
            el = el.aria_selected(selected);
        }
        if let Some(tip) = self.tooltip {
            if let Some(shortcut) = self.shortcut {
                el = el.tooltip(tooltip_with_kbd(tip, shortcut, self.p));
            } else {
                el = el.tooltip(tooltip(tip));
            }
        }
        if let Some((glyph, color)) = self.left_icon {
            el = el.child(icon_sized(
                glyph,
                color.unwrap_or(default_icon_color),
                icon_px,
            ));
        }
        if let Some(label) = self.label {
            el = el.child(label);
        }
        if let Some((glyph, color)) = self.right_icon {
            el = el.child(icon_sized(
                glyph,
                color.unwrap_or(default_icon_color),
                icon_px,
            ));
        }
        el
    }
}

impl RenderOnce for ButtonBuilder {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

#[cfg(test)]
mod tests {
    use super::{Button, ButtonSize};
    use crate::theme::{colors::contrast_ratio, Accent, ThemeCatalog, OZTON_THEME_ID};

    #[test]
    fn actions_keep_readable_labels_and_disabled_buttons_lose_emphasis() {
        let mut catalog = ThemeCatalog::default();
        for light in [true, false] {
            for (accent, _) in Accent::ALL {
                let (_, colors) =
                    catalog.resolve(OZTON_THEME_ID, light, accent, &Default::default());
                let p = colors.to_palette(light);
                let disabled = Button::Secondary.colors(p, false);
                for kind in [
                    Button::Primary,
                    Button::Secondary,
                    Button::Selected,
                    Button::Destructive,
                ] {
                    assert_eq!(kind.colors(p, false), disabled);
                    let colors = kind.colors(p, true);
                    for c in [&colors, &disabled] {
                        let ratio = contrast_ratio(u32::from(c.label) >> 8, u32::from(c.fill) >> 8);
                        assert!(ratio >= 4.5, "contrast {ratio} for {c:?}");
                    }
                }
                assert_ne!(
                    Button::Primary.colors(p, true),
                    Button::Selected.colors(p, true)
                );
            }
        }
    }

    #[test]
    fn button_sizes_stay_monotonic_and_square_variants_match_height() {
        assert!(ButtonSize::Xs.height_px() < ButtonSize::Sm.height_px());
        assert!(ButtonSize::Sm.height_px() < ButtonSize::Md.height_px());
        assert!(ButtonSize::Icon.is_square());
        assert!(ButtonSize::IconSm.is_square());
        assert!(!ButtonSize::Md.is_square());
    }
}
