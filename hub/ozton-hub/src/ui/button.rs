//! Ozton button presets backed by GPUI Kit.

use gpui::{prelude::*, *};
use gpui_component::{
    button::{Button as KitButton, ButtonVariants},
    Disableable as _, Sizable as _, Size,
};

use super::icons::icon_sized;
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
    /// 26×26 compact square icon-only button.
    IconSm,
}

impl ButtonSize {
    pub(crate) const fn height_px(self) -> f32 {
        match self {
            Self::Xs => 24.,
            Self::Sm => 28.,
            Self::Md => 32.,
            Self::IconSm => 26.,
        }
    }

    pub(crate) const fn icon_px(self) -> f32 {
        match self {
            Self::Xs | Self::IconSm => 13.,
            Self::Sm => 14.,
            Self::Md => 15.,
        }
    }

    pub(crate) const fn is_square(self) -> bool {
        matches!(self, Self::IconSm)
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
            ButtonSize::Md => Size::Medium,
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

    pub(crate) fn icon_component(
        self,
        id: impl Into<ElementId>,
        size: ButtonSize,
        enabled: bool,
        p: Palette,
        glyph: &'static str,
    ) -> KitButton {
        let color = if !enabled {
            p.dim
        } else if matches!(self, Self::Primary | Self::Destructive) {
            self.colors(p, true).label
        } else {
            p.muted
        };
        self.component_sized(id, size, enabled, p)
            .child(icon_sized(glyph, color, size.icon_px()))
    }
}
