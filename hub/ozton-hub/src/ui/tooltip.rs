//! Tooltip builder helpers backed by `gpui_component::tooltip::Tooltip`.

use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip as KitTooltip;

use super::kbd::{parse_shortcut, KbdGroup};
use crate::theme::{ui_px, Palette};

/// Standard text-only tooltip builder compatible with GPUI `.tooltip(...)`.
pub(crate) fn tooltip(
    label: impl Into<SharedString>,
) -> impl Fn(&mut Window, &mut App) -> AnyView + 'static {
    let label = label.into();
    move |w, cx| KitTooltip::new(label.clone()).build(w, cx)
}

/// Tooltip builder rendering a label alongside grouped `<kbd>` shortcut keycaps.
pub(crate) fn tooltip_with_kbd(
    label: impl Into<SharedString>,
    shortcut: impl Into<SharedString>,
    p: Palette,
) -> impl Fn(&mut Window, &mut App) -> AnyView + 'static {
    let label = label.into();
    let shortcut = shortcut.into();
    move |w, cx| {
        let label = label.clone();
        let shortcut = shortcut.clone();
        let has_shortcut = !parse_shortcut(shortcut.as_ref()).is_empty();
        let view = if has_shortcut {
            KitTooltip::element(move |_, _| {
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(div().min_w_0().child(label.clone()))
                    .child(KbdGroup::from_shortcut(shortcut.as_ref(), p).compact())
            })
        } else {
            KitTooltip::new(label)
        };
        // `Theme::sync_base` does not update `Theme::tokens.popover`.
        view.bg(p.raised)
            .py_1()
            .text_size(ui_px(11.5))
            .line_height(ui_px(16.))
            .build(w, cx)
    }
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
