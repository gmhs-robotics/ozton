//! Subtle `<kbd>` keycap and key-chord primitives backed by `gpui_component::kbd::Kbd`.

use gpui::{prelude::*, *};
use gpui_component::kbd::Kbd as KitKbd;

use crate::theme::{mono_font, ui_px, Palette};

/// Parse a human-readable shortcut string (e.g. `"Ctrl+Shift+B"`, `"Ctrl+,"`, `"Ctrl++"`)
/// into individual keycap tokens.
pub(crate) fn parse_shortcut(shortcut: &str) -> Vec<&str> {
    let trimmed = shortcut.trim();
    if trimmed.is_empty() {
        return Vec::new();
    }
    if trimmed == "+" {
        return vec!["+"];
    }

    let mut keys = Vec::new();
    let mut start = 0usize;
    let bytes = trimmed.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'+' {
            if i > start {
                let token = trimmed[start..i].trim();
                if !token.is_empty() {
                    keys.push(token);
                }
                start = i + 1;
            } else {
                // Leading '+' or second '+' in "Ctrl++" represents the literal '+' key.
                keys.push("+");
                start = i + 1;
            }
        }
        i += 1;
    }
    if start < trimmed.len() {
        let token = trimmed[start..].trim();
        if !token.is_empty() {
            keys.push(token);
        }
    }
    keys
}

/// Single keycap badge backed by `gpui_component::kbd::Kbd`.
#[derive(IntoElement)]
pub(crate) struct Kbd {
    label: SharedString,
    p: Palette,
    compact: bool,
}

impl Kbd {
    pub(crate) fn new(label: impl Into<SharedString>, p: Palette) -> Self {
        Self {
            label: label.into(),
            p,
            compact: false,
        }
    }

    /// Use tighter padding and smaller text for tooltips and context menus.
    pub(crate) fn compact(mut self) -> Self {
        self.compact = true;
        self
    }

    fn into_component(self) -> KitKbd {
        let kbd = KitKbd::label(self.label)
            .outline()
            // `Theme::sync_base` does not update `Theme::tokens.background`.
            .bg(self.p.bg)
            .font_family(mono_font());
        if self.compact {
            kbd.py(ui_px(0.5))
                .min_w(ui_px(16.))
                .text_size(ui_px(10.))
                .line_height(ui_px(13.))
        } else {
            kbd.px_1p5()
                .py(ui_px(1.))
                .text_size(ui_px(11.))
                .line_height(ui_px(15.))
        }
    }
}

impl RenderOnce for Kbd {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_component()
    }
}

/// Convenience helper for a single keycap badge.
pub(crate) fn kbd_cap(label: impl Into<SharedString>, p: Palette) -> Kbd {
    Kbd::new(label, p)
}

/// Group of one or more keycaps representing a chord (e.g. `Ctrl` `Shift` `B`).
#[derive(IntoElement)]
pub(crate) struct KbdGroup {
    keys: Vec<SharedString>,
    p: Palette,
    compact: bool,
}

impl KbdGroup {
    pub(crate) fn new(keys: &[&str], p: Palette) -> Self {
        Self {
            keys: keys.iter().map(|k| SharedString::from(*k)).collect(),
            p,
            compact: false,
        }
    }

    /// Build a `KbdGroup` by splitting a chord string like `"Ctrl+Shift+B"` or `"F1"`.
    pub(crate) fn from_shortcut(shortcut: &str, p: Palette) -> Self {
        let keys = parse_shortcut(shortcut)
            .into_iter()
            .map(|k| SharedString::from(k.to_owned()))
            .collect();
        Self {
            keys,
            p,
            compact: false,
        }
    }

    pub(crate) fn compact(mut self) -> Self {
        self.compact = true;
        self
    }

    pub(crate) fn into_div(self) -> Div {
        let p = self.p;
        let compact = self.compact;
        div()
            .flex()
            .flex_none()
            .items_center()
            .gap(ui_px(if compact { 3. } else { 4. }))
            .children(self.keys.into_iter().map(move |key| {
                let kbd = Kbd::new(key, p);
                if compact {
                    kbd.compact()
                } else {
                    kbd
                }
            }))
    }
}

impl RenderOnce for KbdGroup {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

#[cfg(test)]
mod tests {
    use super::parse_shortcut;

    #[test]
    fn parses_single_chords_punctuation_and_literal_plus() {
        assert_eq!(parse_shortcut("F1"), vec!["F1"]);
        assert_eq!(parse_shortcut("Ctrl+Shift+B"), vec!["Ctrl", "Shift", "B"]);
        assert_eq!(parse_shortcut("Ctrl+,"), vec!["Ctrl", ","]);
        assert_eq!(parse_shortcut("Ctrl+`"), vec!["Ctrl", "`"]);
        assert_eq!(parse_shortcut("Ctrl++"), vec!["Ctrl", "+"]);
        assert_eq!(parse_shortcut("+"), vec!["+"]);
        assert_eq!(parse_shortcut("  "), Vec::<&str>::new());
    }
}
