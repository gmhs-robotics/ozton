//! Font selection and synchronization with `gpui_component::Theme`.
use std::sync::OnceLock;

use gpui::{App, Window};
use gpui_component::{Theme, ThemeMode};

use super::Palette;

static UI_FONT: OnceLock<String> = OnceLock::new();
static MONO_FONT: OnceLock<String> = OnceLock::new();

pub fn init_fonts(cx: &App) {
    if let Err(err) = cx
        .text_system()
        .add_fonts(vec![std::borrow::Cow::Borrowed(include_bytes!(
            "../../assets/Inter.ttf"
        ))])
    {
        crate::desktop_journal::event("ERROR", "fonts", format!("Could not load Inter: {err}"));
    }
    let available = cx.text_system().all_font_names();
    let pick = |candidates: &[&str], fallback: &str| {
        candidates
            .iter()
            .find(|name| available.iter().any(|f| f == **name))
            .map(|s| (*s).to_owned())
            .unwrap_or_else(|| fallback.to_owned())
    };
    let _ = UI_FONT.set(pick(
        &[
            "SF Pro Text",
            "Inter",
            "Segoe UI",
            "Noto Sans",
            "Liberation Sans",
        ],
        ".SystemUIFont",
    ));
    let _ = MONO_FONT.set(pick(
        &[
            "SF Mono",
            "Menlo",
            "Consolas",
            "Liberation Mono",
            "Cascadia Mono",
            "JetBrains Mono",
        ],
        "monospace",
    ));
}

pub fn apply_fonts(cx: &mut App) {
    let ui = ui_font();
    let mono = mono_font();
    let theme = Theme::global_mut(cx);
    theme.font_family = ui.into();
    theme.mono_font_family = mono.into();
}

pub fn ui_font() -> &'static str {
    UI_FONT.get().map_or("Inter", String::as_str)
}

pub fn mono_font() -> &'static str {
    MONO_FONT.get().map_or("monospace", String::as_str)
}

/// Syncs `gpui_component::Theme` colors with the resolved Ozton `Palette` so
/// embedded library widgets (`Input`, `Textarea`, `Tooltip`) match every theme.
pub fn sync_gpui_theme(palette: Palette, window: Option<&mut Window>, cx: &mut App) {
    let target_mode = if palette.is_light {
        ThemeMode::Light
    } else {
        ThemeMode::Dark
    };
    if Theme::global(cx).is_dark() == palette.is_light {
        Theme::change(target_mode, window, cx);
    }
    let theme = Theme::global_mut(cx);
    theme.font_family = ui_font().into();
    theme.mono_font_family = mono_font().into();
    theme.background = palette.bg.into();
    theme.foreground = palette.text.into();
    theme.popover = palette.panel.into();
    theme.popover_foreground = palette.text.into();
    theme.primary = palette.accent.into();
    theme.primary_foreground = palette.on_action.into();
    theme.secondary = palette.raised.into();
    theme.secondary_foreground = palette.text.into();
    theme.muted = palette.raised.into();
    theme.muted_foreground = palette.dim.into();
    theme.accent = palette.raised.into();
    theme.accent_foreground = palette.text.into();
    theme.danger = palette.danger.into();
    theme.danger_foreground = palette.on_danger.into();
    theme.border = palette.border.into();
    theme.input = palette.border.into();
    theme.ring = palette.accent.into();
    theme.caret = palette.accent.into();
    theme.link = palette.accent.into();
    Theme::sync_base(cx);
}
