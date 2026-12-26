//! Reusable right-click context menu with `KbdGroup` shortcut badges,
//! viewport edge clamping, scrolling, and keyboard/backdrop dismissal.

use std::rc::Rc;

use gpui::{prelude::*, *};

use super::{icons::icon_sized, kbd::KbdGroup};
use crate::theme::{ui_font, ui_px, Palette};

pub(crate) type MenuAction<V> = Rc<dyn Fn(&mut V, &mut Window, &mut Context<V>)>;

pub(crate) enum MenuItem<V: 'static, S> {
    Header(SharedString),
    Separator,
    Action {
        label: String,
        glyph: Option<&'static str>,
        shortcut: Option<S>,
        active: bool,
        enabled: bool,
        danger: bool,
        run: MenuAction<V>,
    },
}

impl<V: 'static, S> MenuItem<V, S> {
    pub(crate) fn header(title: impl Into<SharedString>) -> Self {
        Self::Header(title.into())
    }

    pub(crate) fn separator() -> Self {
        Self::Separator
    }

    pub(crate) fn action(
        label: impl Into<String>,
        glyph: Option<&'static str>,
        shortcut: Option<S>,
        f: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph,
            shortcut,
            active: false,
            enabled: true,
            danger: false,
            run: Rc::new(f),
        }
    }

    pub(crate) fn toggle(
        label: impl Into<String>,
        active: bool,
        f: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph: if active { Some("check") } else { None },
            shortcut: None,
            active,
            enabled: true,
            danger: false,
            run: Rc::new(f),
        }
    }

    pub(crate) fn danger(
        label: impl Into<String>,
        glyph: Option<&'static str>,
        f: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph,
            shortcut: None,
            active: false,
            enabled: true,
            danger: true,
            run: Rc::new(f),
        }
    }

    pub(crate) fn enabled(mut self, value: bool) -> Self {
        if let Self::Action { enabled, .. } = &mut self {
            *enabled = value;
        }
        self
    }

    pub(crate) fn with_shortcut(mut self, value: S) -> Self {
        if let Self::Action { shortcut, .. } = &mut self {
            *shortcut = Some(value);
        }
        self
    }

    pub(crate) fn estimated_height(&self) -> f32 {
        match self {
            Self::Separator => 9.0,
            Self::Header(_) => 22.0,
            Self::Action { .. } => 28.0,
        }
    }
}

pub(crate) struct ContextMenu<V: 'static, S> {
    pub position: Point<Pixels>,
    pub items: Vec<MenuItem<V, S>>,
}

/// Clamp a popup origin `(x, y)` so the menu stays inside the viewport with `margin` padding.
pub(crate) fn clamp_menu_position(
    pos: (f32, f32),
    menu_size: (f32, f32),
    viewport: (f32, f32),
    margin: f32,
) -> (f32, f32) {
    let available_w = (viewport.0 - 2.0 * margin).max(0.0);
    let available_h = (viewport.1 - 2.0 * margin).max(0.0);
    let clamped_w = menu_size.0.min(available_w);
    let clamped_h = menu_size.1.min(available_h);
    let max_x = (viewport.0 - clamped_w - margin).max(margin);
    let max_y = (viewport.1 - clamped_h - margin).max(margin);
    (pos.0.clamp(margin, max_x), pos.1.clamp(margin, max_y))
}

impl<V: 'static, S> ContextMenu<V, S> {
    pub(crate) fn new(position: Point<Pixels>, items: Vec<MenuItem<V, S>>) -> Self {
        Self { position, items }
    }

    /// Render the context menu inside a full-viewport backdrop that dismisses on outside click
    /// or `Escape`, with automatic viewport clamping and vertical scrolling.
    pub(crate) fn render(
        &self,
        p: Palette,
        w: &Window,
        cx: &Context<V>,
        dismiss: fn(&mut V),
        shortcut_text: impl Fn(&S) -> String,
    ) -> Stateful<Div> {
        let has_shortcuts = self.items.iter().any(|item| {
            matches!(
                item,
                MenuItem::Action {
                    shortcut: Some(_),
                    ..
                }
            )
        });
        let width = if has_shortcuts { 304.0_f32 } else { 236.0_f32 };
        let est_height = self
            .items
            .iter()
            .fold(12.0_f32, |acc, item| acc + item.estimated_height());
        let vp = w.viewport_size();
        let rem_size = w.rem_size();
        let margin = 8.0_f32;
        let available_width = (vp.width - px(margin * 2.)).max(px(0.));
        let available_height = (vp.height - px(margin * 2.)).max(px(0.));
        let menu_width = ui_px(width).to_pixels(rem_size).min(available_width);
        let menu_height = ui_px(est_height).to_pixels(rem_size).min(available_height);
        let (x, y) = clamp_menu_position(
            (f32::from(self.position.x), f32::from(self.position.y)),
            (f32::from(menu_width), f32::from(menu_height)),
            (f32::from(vp.width), f32::from(vp.height)),
            margin,
        );

        let mut list = div()
            .id("context-menu-list")
            .role(Role::Menu)
            .flex()
            .flex_col()
            .w(menu_width)
            .max_h(available_height)
            .overflow_y_scroll()
            .py_1()
            .rounded_lg()
            .border_1()
            .border_color(p.border)
            .bg(p.raised)
            .shadow_lg()
            .font_family(ui_font())
            .text_size(ui_px(12.))
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|_, _, _, cx| cx.stop_propagation()),
            )
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|_, _, _, cx| cx.stop_propagation()),
            );

        for (idx, item) in self.items.iter().enumerate() {
            match item {
                MenuItem::Separator => {
                    list = list.child(div().flex_none().h_px().my_1().mx_2().bg(p.border));
                }
                MenuItem::Header(title) => {
                    list = list.child(
                        div()
                            .flex_none()
                            .px_3()
                            .pt_1()
                            .pb_0p5()
                            .text_size(ui_px(10.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .truncate()
                            .child(title.clone()),
                    );
                }
                MenuItem::Action {
                    label,
                    glyph,
                    shortcut,
                    active,
                    enabled,
                    danger,
                    run,
                } => {
                    let fg = if !enabled {
                        p.dim
                    } else if *danger {
                        p.danger
                    } else if *active {
                        p.accent
                    } else {
                        p.text
                    };
                    let icon_col = if *danger {
                        p.danger
                    } else if *active {
                        p.accent
                    } else {
                        p.muted
                    };
                    let action = run.clone();
                    let row = div()
                        .id(("ctx-item", idx))
                        .role(Role::MenuItem)
                        .flex()
                        .flex_none()
                        .items_center()
                        .justify_between()
                        .gap_3()
                        .h(ui_px(28.))
                        .mx_1()
                        .px_2()
                        .rounded_md()
                        .text_color(fg)
                        .when(*enabled, |el| {
                            el.cursor_pointer()
                                .hover(move |s| s.bg(p.panel))
                                .on_click(cx.listener(move |view, _, w, cx| {
                                    dismiss(view);
                                    action(view, w, cx);
                                    cx.notify();
                                }))
                        })
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .min_w_0()
                                .child(
                                    div()
                                        .w(ui_px(16.))
                                        .flex()
                                        .flex_none()
                                        .items_center()
                                        .justify_center()
                                        .children(glyph.map(|g| icon_sized(g, icon_col, 14.))),
                                )
                                .child(div().truncate().child(label.clone())),
                        )
                        .children(shortcut.as_ref().map(|action| {
                            KbdGroup::from_shortcut(&shortcut_text(action), p).compact()
                        }));
                    list = list.child(row);
                }
            }
        }

        div()
            .id("ctx-backdrop")
            .absolute()
            .inset_0()
            .occlude()
            .on_key_down(cx.listener(move |view, e: &KeyDownEvent, _, cx| {
                if e.keystroke.key == "escape" {
                    dismiss(view);
                    cx.stop_propagation();
                    cx.notify();
                }
            }))
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |view, _, _, cx| {
                    dismiss(view);
                    cx.notify();
                }),
            )
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(move |view, _, _, cx| {
                    dismiss(view);
                    cx.notify();
                }),
            )
            .child(div().absolute().left(px(x)).top(px(y)).child(list))
    }
}

#[cfg(test)]
mod tests {
    use super::clamp_menu_position;

    #[test]
    fn clamps_menu_inside_viewport_edges() {
        assert_eq!(
            clamp_menu_position((100., 120.), (200., 150.), (1200., 800.), 8.),
            (100., 120.)
        );
        // Past bottom-right edge snaps back cleanly with 8px margin.
        assert_eq!(
            clamp_menu_position((1150., 760.), (200., 150.), (1200., 800.), 8.),
            (992., 642.)
        );
        // Negative / out-of-bounds top-left clamps to margin.
        assert_eq!(
            clamp_menu_position((-10., 2.), (200., 150.), (1200., 800.), 8.),
            (8., 8.)
        );
        // Tiny viewport smaller than menu still pins to margin without panicking.
        assert_eq!(
            clamp_menu_position((50., 50.), (240., 400.), (180., 120.), 8.),
            (8., 8.)
        );
    }
}
