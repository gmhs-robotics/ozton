//! Tooltip builder helpers with optional `KbdGroup` keycap shortcuts.

use gpui::{prelude::*, *};

use super::kbd::KbdGroup;
use crate::theme::{ui_font, ui_px, Palette};

/// Standard text-only tooltip builder compatible with GPUI `.tooltip(...)`.
pub(crate) fn tooltip(
    label: impl Into<SharedString>,
) -> impl Fn(&mut Window, &mut App) -> AnyView + 'static {
    let label = label.into();
    move |w, cx| gpui_component::tooltip::Tooltip::new(label.clone()).build(w, cx)
}

/// Tooltip builder rendering a label alongside subtle `<kbd>` shortcut keycaps.
pub(crate) fn tooltip_with_kbd(
    label: impl Into<SharedString>,
    shortcut: impl Into<SharedString>,
    p: Palette,
) -> impl Fn(&mut Window, &mut App) -> AnyView + 'static {
    let label = label.into();
    let shortcut = shortcut.into();
    move |_w, cx| {
        let label = label.clone();
        let shortcut = shortcut.clone();
        cx.new(|_| KbdTooltipView { label, shortcut, p }).into()
    }
}

struct KbdTooltipView {
    label: SharedString,
    shortcut: SharedString,
    p: Palette,
}

impl Render for KbdTooltipView {
    fn render(&mut self, _window: &mut Window, _cx: &mut Context<Self>) -> impl IntoElement {
        let p = self.p;
        div()
            .px_2()
            .py_1()
            .rounded_md()
            .border_1()
            .border_color(p.border)
            .bg(p.raised)
            .shadow_md()
            .flex()
            .items_center()
            .gap_2()
            .font_family(ui_font())
            .text_size(ui_px(11.5))
            .line_height(ui_px(16.))
            .text_color(p.text)
            .child(self.label.clone())
            .when(!self.shortcut.is_empty(), |el| {
                el.child(KbdGroup::from_shortcut(self.shortcut.as_ref(), p).compact())
            })
    }
}
