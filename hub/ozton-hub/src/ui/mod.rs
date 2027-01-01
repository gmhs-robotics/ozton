//! Shared Ozton controls and adapters for GPUI Kit.

pub(crate) mod button;
pub(crate) mod context_menu;
pub(crate) mod form;
pub(crate) mod gamepad;
pub(crate) mod icons;
pub(crate) mod kbd;
pub(crate) mod rail {
    //! Blender-style vertical icon tab rail attached to the left edge of sidebars and panels.
    use gpui::{prelude::*, *};
    use gpui_component::tooltip::Tooltip;

    use super::{icons::icon, interactive};
    use crate::theme::{ui_px, Palette};

    #[derive(Clone, Copy)]
    pub(crate) struct RailItem {
        pub glyph: &'static str,
        pub label: &'static str,
        pub dot: Option<Rgba>,
    }

    impl RailItem {
        pub(crate) const fn new(glyph: &'static str, label: &'static str) -> Self {
            Self {
                glyph,
                label,
                dot: None,
            }
        }

        pub(crate) const fn with_dot(mut self, color: Option<Rgba>) -> Self {
            self.dot = color;
            self
        }
    }

    /// Renders a sleek vertical icon strip flush against the left edge of a panel or sidebar.
    pub(crate) fn vertical_rail<V: 'static>(
        scope: &'static str,
        items: &[RailItem],
        selected: usize,
        p: Palette,
        cx: &Context<V>,
        on_select: impl Fn(&mut V, usize, &mut Window, &mut Context<V>) + Clone + 'static,
    ) -> Div {
        let mut rail = div()
            .flex()
            .flex_col()
            .flex_none()
            .items_center()
            .w(ui_px(38.))
            .py_1p5()
            .gap_1()
            .bg(p.bg);

        for (idx, item) in items.iter().copied().enumerate() {
            let active = idx == selected;
            let on_select = on_select.clone();
            let label = item.label;
            rail = rail.child(
                div()
                    .id((scope, idx))
                    .relative()
                    .w(ui_px(38.))
                    .h(ui_px(34.))
                    .flex()
                    .items_center()
                    .justify_center()
                    .map(|el| interactive(el, p))
                    .role(Role::Tab)
                    .aria_selected(active)
                    .aria_label(label)
                    .bg(if active { p.panel } else { rgba(0x00000000) })
                    .when(!active, |el| el.hover(move |s| s.bg(p.raised)))
                    .tooltip(move |w, cx| Tooltip::new(label).build(w, cx))
                    .when(active, |el| {
                        el.child(
                            div()
                                .absolute()
                                .left_0()
                                .top(ui_px(5.))
                                .bottom(ui_px(5.))
                                .w(ui_px(2.5))
                                .rounded_r_sm()
                                .bg(p.accent),
                        )
                    })
                    .child(icon(item.glyph, if active { p.accent } else { p.dim }))
                    .when_some(item.dot, |el, dot| {
                        el.child(
                            div()
                                .absolute()
                                .top(ui_px(5.))
                                .right(ui_px(5.))
                                .size(ui_px(6.))
                                .rounded_full()
                                .bg(dot),
                        )
                    })
                    .on_click(cx.listener(move |view, _, w, cx| {
                        on_select(view, idx, w, cx);
                        cx.notify();
                    })),
            );
        }

        rail
    }
}
pub(crate) mod sections;
pub(crate) mod segment {
    //! Segmented control primitives for mutually exclusive choices.

    use gpui::{prelude::*, *};
    use gpui_component::{
        button::{Toggle, ToggleGroup},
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
}
pub(crate) mod switch {
    //! Ozton-themed GPUI Kit switch.

    use gpui::*;
    use gpui_component::{switch::Switch as KitSwitch, Disableable as _};

    /// Convenience pill toggle switch bound directly to a view callback.
    pub(crate) fn toggle_switch<V: 'static>(
        id: impl Into<ElementId>,
        checked: bool,
        enabled: bool,
        cx: &Context<V>,
        on_toggle: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
    ) -> KitSwitch {
        KitSwitch::new(id)
            .checked(checked)
            .disabled(!enabled)
            .on_change(cx.listener(move |view, _, w, cx| {
                on_toggle(view, w, cx);
                cx.notify();
            }))
    }
}
pub(crate) mod tooltip {
    //! Tooltip builder helpers backed by `gpui_component::tooltip::Tooltip`.

    use gpui::*;
    use gpui_component::tooltip::Tooltip as KitTooltip;

    /// Standard text-only tooltip builder compatible with GPUI `.tooltip(...)`.
    pub(crate) fn tooltip(
        label: impl Into<SharedString>,
    ) -> impl Fn(&mut Window, &mut App) -> AnyView + 'static {
        let label = label.into();
        move |w, cx| KitTooltip::new(label.clone()).build(w, cx)
    }

    /// Shortcuts for Kit controls that accept text-only tooltips.
    pub(crate) fn shortcut_hint(
        label: impl Into<SharedString>,
        shortcut: impl AsRef<str>,
    ) -> SharedString {
        let label = label.into();
        let shortcut = shortcut.as_ref();
        if shortcut.is_empty() {
            label
        } else {
            format!("{label} ({shortcut})").into()
        }
    }
}

pub(crate) use button::{Button, ButtonSize};
pub(crate) use context_menu::ContextMenu;
pub(crate) use form::Form;
use gpui::{prelude::*, *};
pub(crate) use icons::icon_sized;
pub(crate) use kbd::{kbd_cap, parse_shortcut, KbdGroup};
pub(crate) use sections::{section_block, setting_row, SectionBlock};
pub(crate) use segment::{segment, segmented_choices, segments};
pub(crate) use switch::toggle_switch;
pub(crate) use tooltip::{shortcut_hint, tooltip};

use crate::theme::Palette;

/// Attach pointer cursor, keyboard tab stop, default mouse-down suppression,
/// and an inset accent focus-visible ring to an interactive element.
pub(crate) fn interactive(el: Stateful<Div>, p: Palette) -> Stateful<Div> {
    el.cursor_pointer()
        .tab_index(0)
        .on_any_mouse_down(|_, window, _| window.prevent_default())
        .focus_visible(move |s| {
            s.shadow(vec![BoxShadow::new(px(0.), px(0.), p.accent.into())
                .spread_radius(px(2.))
                .inset()])
        })
}

/// Convert a boolean state into an AccessKit `Toggled` attribute.
pub(crate) fn toggled(active: bool) -> gpui::accesskit::Toggled {
    if active {
        gpui::accesskit::Toggled::True
    } else {
        gpui::accesskit::Toggled::False
    }
}
