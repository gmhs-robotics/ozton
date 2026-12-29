//! Ozton menu rows composed with GPUI Kit popup behavior.

use std::rc::Rc;

use gpui::{prelude::*, *};
use gpui_component::menu::{PopupMenu, PopupMenuItem};

use super::{icons::icon_sized, kbd::KbdGroup};
use crate::{
    app::keybindings::ShortcutAction,
    shell::{commands::Command, Hub},
    theme::Palette,
};

pub(crate) enum MenuItem {
    Header(SharedString),
    Separator,
    Submenu(&'static str, Vec<Self>),
    Action {
        label: String,
        glyph: Option<&'static str>,
        shortcut: Option<ShortcutAction>,
        active: bool,
        enabled: bool,
        danger: bool,
        command: Command,
    },
}

impl MenuItem {
    pub(crate) fn header(title: impl Into<SharedString>) -> Self {
        Self::Header(title.into())
    }

    pub(crate) fn separator() -> Self {
        Self::Separator
    }

    pub(crate) fn action(
        label: impl Into<String>,
        glyph: Option<&'static str>,
        shortcut: Option<ShortcutAction>,
        command: Command,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph,
            shortcut,
            active: false,
            enabled: true,
            danger: false,
            command,
        }
    }

    pub(crate) fn toggle(label: impl Into<String>, active: bool, command: Command) -> Self {
        Self::Action {
            label: label.into(),
            glyph: if active { Some("check") } else { None },
            shortcut: None,
            active,
            enabled: true,
            danger: false,
            command,
        }
    }

    pub(crate) fn danger(
        label: impl Into<String>,
        glyph: Option<&'static str>,
        command: Command,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph,
            shortcut: None,
            active: false,
            enabled: true,
            danger: true,
            command,
        }
    }

    pub(crate) fn enabled(mut self, value: bool) -> Self {
        if let Self::Action { enabled, .. } = &mut self {
            *enabled = value;
        }
        self
    }

    pub(crate) fn with_shortcut(mut self, value: ShortcutAction) -> Self {
        if let Self::Action { shortcut, .. } = &mut self {
            *shortcut = Some(value);
        }
        self
    }

    pub(crate) fn resolve(mut self, hub: &Hub) -> Self {
        match &mut self {
            Self::Submenu(_, children) => {
                *children = std::mem::take(children)
                    .into_iter()
                    .map(|child| child.resolve(hub))
                    .collect();
            }
            Self::Action {
                enabled,
                shortcut,
                command,
                ..
            } => {
                *enabled &= command.enabled(hub);
                *shortcut = shortcut.or_else(|| command.shortcut(hub));
            }
            _ => {}
        }
        self
    }

    pub(crate) fn into_popup(
        self,
        p: Palette,
        keybindings: &crate::app::keybindings::Keybindings,
        owner: WeakEntity<Hub>,
        window: &mut Window,
        cx: &mut App,
    ) -> PopupMenuItem {
        match self {
            Self::Header(label) => PopupMenuItem::label(label),
            Self::Separator => PopupMenuItem::separator(),
            Self::Submenu(label, children) => {
                let max_height = (window.viewport_size().height - px(18.)).max(px(0.));
                let submenu = PopupMenu::build(window, cx, |menu, window, cx| {
                    children.into_iter().fold(
                        menu.scrollable(true).max_h(max_height),
                        |menu, child| {
                            menu.item(child.into_popup(p, keybindings, owner.clone(), window, cx))
                        },
                    )
                });
                PopupMenuItem::submenu(label, submenu)
            }
            Self::Action {
                label,
                glyph,
                shortcut,
                active,
                enabled,
                danger,
                command,
            } => {
                let shortcut = shortcut
                    .map(|action| keybindings.display_for(action))
                    .filter(|text| !text.is_empty());
                let accessible =
                    super::shortcut_hint(label.clone(), shortcut.as_deref().unwrap_or(""));
                PopupMenuItem::element(move |_, _| {
                    let color = if !enabled {
                        p.dim
                    } else if danger {
                        p.danger
                    } else {
                        p.text
                    };
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .w_full()
                        .text_color(color)
                        .when_some(
                            glyph.filter(|glyph| !(active && *glyph == "check")),
                            |row, glyph| row.child(icon_sized(glyph, color, 14.)),
                        )
                        .child(div().flex_1().min_w_0().truncate().child(label.clone()))
                        .when_some(shortcut.as_deref(), |row, shortcut| {
                            row.child(KbdGroup::from_shortcut(shortcut, p).compact())
                        })
                })
                .accessibility_label(accessible)
                .checked(active)
                .disabled(!enabled)
                .on_click(move |_, window, cx| {
                    owner
                        .update(cx, |hub, cx| {
                            hub.dispatch(command.clone(), window, cx);
                        })
                        .ok();
                })
            }
        }
    }
}

pub(crate) struct ContextMenu {
    pub window: WindowId,
    pub focus: FocusHandle,
    pub position: Point<Pixels>,
    pub popup: Entity<PopupMenu>,
    pub _dismiss: Subscription,
}

impl ContextMenu {
    pub(crate) fn render<V: 'static>(
        &self,
        cx: &Context<V>,
        dismiss: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
    ) -> Stateful<Div> {
        let backdrop = Rc::new(dismiss);
        let right = backdrop.clone();
        div()
            .id("context-menu-backdrop")
            .absolute()
            .inset_0()
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |view, _, window, cx| {
                    backdrop(view, window, cx);
                }),
            )
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(move |view, _, window, cx| {
                    right(view, window, cx);
                }),
            )
            .child(
                anchored()
                    .position(self.position)
                    .snap_to_window_with_margin(px(8.))
                    .child(
                        div()
                            .absolute()
                            .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                            .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
                            .child(self.popup.clone()),
                    ),
            )
    }
}
