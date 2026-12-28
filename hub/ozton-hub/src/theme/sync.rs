//! Font selection and synchronization with `gpui_component::Theme` (1.1.0).
//!
//! ## Token limitations in `gpui-component` 1.1.0
//! The following styling details are hardcoded or un-tokenized in the local
//! `gpui-component` 1.1.0 public API and cannot be customized via `Theme`:
//! - **Buttons**: Outline `Danger`/`Info`/`Warning`/`Success` borders mix with
//!   `transparent_white()` at `0.4`, and outline fills use fixed `0.1`/`0.2`/`0.4`
//!   opacities. Dark-mode `Ghost` hover uses `tokens.accent.opacity(0.5)`.
//!   `Text` uses `foreground.opacity(0.9)`/`0.7`. Disabled uses
//!   `muted_foreground.opacity(0.5)` and `0.15` alpha (upstream bug: `Secondary`
//!   uses `opacity(1.5)`, clamping to `1.0`). Loading uses element `opacity(0.8)`.
//!   `Default` outline/disabled background uses `Theme::input_background()`,
//!   fixed to `input.mix_oklab(transparent, 0.3)` in dark mode and `background`
//!   in light mode.
//! - **Switch**: No `switch_checked` track token (always `tokens.primary`
//!   unless overridden per instance with `.color()`). No separate checked vs.
//!   unchecked thumb token (single `tokens.switch_thumb` is shared by both
//!   states, so this module picks a thumb color legible on both). No unchecked
//!   track border token (hardcoded `transparent` until focus-visible). Disabled
//!   track uses fixed `opacity(0.5)`.
//! - **Checkbox**: No dedicated `checkbox*` tokens (compose `gpui_base::Checkbox`
//!   directly for custom indicator colors). Unchecked fill uses
//!   `Theme::input_background()`. Unchecked border is hardcoded to
//!   `muted_foreground`. Checked/indeterminate fill and border always use
//!   `primary`/`tokens.primary`, and the mark uses `primary_foreground`
//!   (`opacity(0.5)` when disabled).
//! - **GroupBox**: `ThemeConfigColors::group_box_title_foreground` is parsed in
//!   schema configs only; it is absent from `ThemeColor`/`ThemeTokens` and
//!   unread by `GroupBox`. Title and footer always use `muted_foreground`;
//!   outline border always uses `border`.
//! - **Sidebar**: Group labels hardcode `sidebar_foreground.opacity(0.7)`. Item
//!   hover hardcodes `sidebar_accent.opacity(0.8)`. Submenu guide shares
//!   `sidebar_border`.
//! - **Tabs / TabBar**: `Segmented` active pill uses `tokens.background` (not
//!   `tokens.tab_active`). `Pill` normal uses `foreground`, hover uses
//!   `tokens.secondary`, and selected uses `tokens.primary`/`primary_foreground`.
//!   `Outline` hover uses `tokens.secondary_hover` and selected uses `primary`.
//!   `Folder` hover uses `tokens.secondary` and separator uses `border`.
//!   `Underline` active indicator is a fixed 2px `primary` bottom border.
//! - **Menus (`PopupMenu` / `MenuItem`)**: Container uses `popover_style`
//!   (`popover`, `popover_foreground`, hardcoded `foreground.alpha(0.1)` ring
//!   and fixed shadow). Item hover/selected shares `tokens.accent` /
//!   `accent_foreground` with ghost button hover. Danger hover/selected bg
//!   hardcodes `danger.opacity(0.12)`. Separators use `border`; submenu/link
//!   icons use `muted_foreground`.
//! - **Key badges (`Kbd`)**: No dedicated `kbd*` tokens. Filled uses
//!   `tokens.muted` + `muted_foreground`; outline uses `tokens.background` +
//!   `border` + `muted_foreground`. Inside `PopupMenu::render_key_binding`,
//!   background, border, and padding are stripped to transparent.
use std::sync::OnceLock;

use gpui::{App, Window};
use gpui_component::{Theme, ThemeMode, theme::ThemeTokens};

use super::Palette;

mod colors;

use colors::theme_colors_for;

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
    let ui = ui_font();
    let mono = mono_font();
    Theme::update(cx, |theme| {
        theme.font_family = ui.into();
        theme.mono_font_family = mono.into();
    });
}

pub fn ui_font() -> &'static str {
    UI_FONT.get().map_or("Inter", String::as_str)
}

pub fn mono_font() -> &'static str {
    MONO_FONT.get().map_or("monospace", String::as_str)
}

/// Syncs `gpui_component::Theme` colors, resolved `ThemeTokens`, fonts, and the
/// `gpui_base::Theme` projection with the active Ozton `Palette`.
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
        apply_palette_to_theme(theme, palette);
    });
}

fn apply_palette_to_theme(theme: &mut Theme, palette: Palette) {
    let colors = theme_colors_for(palette);
    theme.font_family = ui_font().into();
    theme.mono_font_family = mono_font().into();
    theme.colors = colors;
    // Overwrite every ThemeToken explicitly so stale gradients or cached
    // backgrounds from a prior ThemeConfig cannot survive when a solid
    // color happens to match colors_before.
    theme.tokens = ThemeTokens::from(colors);
}
