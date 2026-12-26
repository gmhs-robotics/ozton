//! Font selection and synchronization with `gpui_component::Theme`.
use std::sync::OnceLock;

use gpui::{rgb, App, Window};
use gpui_component::{theme::ThemeTokens, Theme, ThemeMode};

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
        crate::app::journal::event("ERROR", "fonts", format!("Could not load Inter: {err}"));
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
    Theme::update(cx, |theme| {
        theme.font_family = ui_font().into();
        theme.mono_font_family = mono_font().into();
    });
}

pub fn ui_font() -> &'static str {
    UI_FONT.get().map_or("Inter", String::as_str)
}

pub fn mono_font() -> &'static str {
    MONO_FONT.get().map_or("monospace", String::as_str)
}

/// Apply Ozton colors to both GPUI Kit's theme fields and resolved control tokens.
pub fn sync_gpui_theme(palette: Palette, window: Option<&mut Window>, cx: &mut App) {
    let target_mode = if palette.is_light {
        ThemeMode::Light
    } else {
        ThemeMode::Dark
    };
    if Theme::global(cx).is_dark() == palette.is_light {
        Theme::change(target_mode, window, cx);
    }

    Theme::update(cx, |theme| {
        let mut colors = theme.colors;
        colors.background = palette.bg.into();
        colors.foreground = palette.text.into();
        colors.popover = palette.panel.into();
        colors.popover_foreground = palette.text.into();
        colors.primary = palette.accent.into();
        colors.primary_foreground = palette.on_action.into();
        colors.secondary = palette.raised.into();
        colors.secondary_foreground = palette.text.into();
        colors.muted = palette.raised.into();
        colors.muted_foreground = palette.dim.into();
        colors.accent = palette.raised.into();
        colors.accent_foreground = palette.text.into();
        colors.danger = palette.danger.into();
        colors.danger_foreground = palette.on_danger.into();
        colors.border = palette.border.into();
        colors.input = palette.border.into();
        colors.ring = palette.accent.into();
        colors.caret = palette.accent.into();
        colors.link = palette.accent.into();

        let shade = rgb(0x121317);
        colors.button_primary = colors.primary;
        colors.button_primary_foreground = colors.primary_foreground;
        colors.button_primary_hover = palette.accent.blend(shade.opacity(0.08)).into();
        colors.button_primary_active = palette.accent.blend(shade.opacity(0.14)).into();
        colors.button_secondary = colors.secondary;
        colors.button_secondary_foreground = colors.secondary_foreground;
        colors.button_secondary_hover = palette.raised.blend(palette.text.opacity(0.08)).into();
        colors.button_secondary_active = palette.raised.blend(palette.text.opacity(0.14)).into();
        colors.button_danger = colors.danger;
        colors.button_danger_foreground = colors.danger_foreground;
        colors.button_danger_hover = palette.danger.blend(shade.opacity(0.08)).into();
        colors.button_danger_active = palette.danger_pressed.into();
        colors.switch = palette.text.into();
        colors.switch_thumb = palette.bg.into();
        colors.tab_foreground = palette.dim.into();
        colors.tab_active_foreground = palette.text.into();
        colors.tab_bar_segmented = if palette.is_light {
            palette.deep.into()
        } else {
            palette.raised.into()
        };

        theme.font_family = ui_font().into();
        theme.mono_font_family = mono_font().into();
        theme.colors = colors;
        // Reset the resolved tokens as well, so an old gradient or fill cannot mask the palette.
        theme.tokens = ThemeTokens::from(colors);
    });
}
