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
