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

use gpui::{App, Hsla, Rgba, Window};
use gpui_component::{Colorize as _, Theme, ThemeColor, ThemeMode, ThemeTokens};

use super::Palette;

const WCAG_NORMAL_TEXT: f64 = 4.5;
const WCAG_UI_COMPONENT: f64 = 3.0;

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

fn hsla(color: Rgba) -> Hsla {
    color.into()
}

/// Mixes `a` toward `b` by `t` (`0.0` = `a`, `1.0` = `b`) in Oklab space.
fn mix_oklab(a: Hsla, b: Hsla, t: f32) -> Hsla {
    a.mix_oklab(b, 1.0 - t.clamp(0.0, 1.0))
}

fn relative_luminance(color: Hsla) -> f64 {
    let rgb = color.to_rgb();
    let channel = |c: f32| {
        let c = f64::from(c.clamp(0.0, 1.0));
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    };
    0.2126 * channel(rgb.r) + 0.7152 * channel(rgb.g) + 0.0722 * channel(rgb.b)
}

fn contrast_ratio(a: Hsla, b: Hsla) -> f64 {
    let la = relative_luminance(a);
    let lb = relative_luminance(b);
    let (hi, lo) = if la >= lb { (la, lb) } else { (lb, la) };
    (hi + 0.05) / (lo + 0.05)
}

fn min_contrast(fg: Hsla, surfaces: &[Hsla]) -> f64 {
    surfaces
        .iter()
        .map(|&bg| contrast_ratio(fg, bg))
        .fold(f64::INFINITY, f64::min)
}

fn best_candidate(candidates: &[Hsla], surfaces: &[Hsla]) -> Hsla {
    let mut best = candidates[0];
    let mut best_ratio = min_contrast(best, surfaces);
    for &candidate in &candidates[1..] {
        let ratio = min_contrast(candidate, surfaces);
        if ratio > best_ratio {
            best = candidate;
            best_ratio = ratio;
        }
    }
    best
}

fn ensure_contrast(preferred: Hsla, surfaces: &[Hsla], fallbacks: &[Hsla], min_ratio: f64) -> Hsla {
    if min_contrast(preferred, surfaces) >= min_ratio {
        return preferred;
    }
    let white = Hsla::white();
    let black = Hsla::black();
    for &candidate in fallbacks {
        if min_contrast(candidate, surfaces) >= min_ratio {
            return candidate;
        }
    }
    let mut all = Vec::with_capacity(fallbacks.len() + 3);
    all.push(preferred);
    all.extend_from_slice(fallbacks);
    all.push(white);
    all.push(black);
    best_candidate(&all, surfaces)
}

/// Shifts a filled surface color subtly away from its foreground polarity so
/// hover/active states stay visually distinct without hurting text contrast.
fn shift_preserving_contrast(bg: Hsla, fg: Hsla, amount: f32) -> Hsla {
    let target = if relative_luminance(fg) < relative_luminance(bg) {
        Hsla::white()
    } else {
        Hsla::black()
    };
    mix_oklab(bg, target, amount)
}

/// Picks a single switch thumb color that contrasts clearly against both the
/// checked (`primary`) and unchecked (`switch`) tracks.
fn switch_thumb_for(primary: Hsla, switch_track: Hsla, palette: Palette) -> Hsla {
    let on_action = hsla(palette.on_action);
    let panel = hsla(palette.panel);
    let text = hsla(palette.text);
    let bg = hsla(palette.bg);
    best_candidate(
        &[on_action, panel, text, bg, Hsla::white(), Hsla::black()],
        &[primary, switch_track],
    )
}

/// Nudges the unchecked switch track toward `outline` when `border` lacks
/// contrast against the app surfaces or fails to separate cleanly from the thumb.
fn switch_track_for(primary: Hsla, palette: Palette) -> (Hsla, Hsla) {
    let bg = hsla(palette.bg);
    let panel = hsla(palette.panel);
    let outline = hsla(palette.outline);
    let border = hsla(palette.border);
    let candidates = [border, mix_oklab(border, outline, 0.5), outline];
    let mut chosen_track = outline;
    let mut chosen_thumb = switch_thumb_for(primary, outline, palette);
    let mut best_score = f64::NEG_INFINITY;
    for track in candidates {
        let thumb = switch_thumb_for(primary, track, palette);
        let track_vis = min_contrast(track, &[bg, panel]);
        let thumb_vis = min_contrast(thumb, &[primary, track]);
        let score = track_vis.min(thumb_vis);
        if track_vis >= WCAG_UI_COMPONENT && thumb_vis >= WCAG_UI_COMPONENT {
            return (track, thumb);
        }
        if score > best_score {
            best_score = score;
            chosen_track = track;
            chosen_thumb = thumb;
        }
    }
    (chosen_track, chosen_thumb)
}

fn theme_colors_for(palette: Palette) -> ThemeColor {
    let mut c = if palette.is_light {
        *ThemeColor::light()
    } else {
        *ThemeColor::dark()
    };

    let bg = hsla(palette.bg);
    let panel = hsla(palette.panel);
    let raised = hsla(palette.raised);
    let deep = hsla(palette.deep);
    let border = hsla(palette.border);
    let outline = hsla(palette.outline);
    let text = hsla(palette.text);
    let muted_label = hsla(palette.muted);
    let dim = hsla(palette.dim);
    let accent = hsla(palette.accent);
    let on_action = hsla(palette.on_action);
    let danger = hsla(palette.danger);
    let danger_pressed = hsla(palette.danger_pressed);
    let on_danger = hsla(palette.on_danger);
    let red = hsla(palette.red);
    let green = hsla(palette.green);
    let blue = hsla(palette.blue);
    let yellow = hsla(palette.yellow);

    // Readable secondary/hint text on bg, panel, raised, and recessed track surfaces.
    // Segmented tabs paint the active pill with `tokens.background`, so the
    // track uses `deep` in light mode and `raised` in dark mode for separation.
    let tab_bar_segmented = if palette.is_light { deep } else { raised };
    let muted_fg = ensure_contrast(
        dim,
        &[bg, panel, raised],
        &[muted_label, text],
        WCAG_NORMAL_TEXT,
    );
    let secondary_fg = ensure_contrast(
        text,
        &[raised, bg, panel],
        &[muted_label, bg],
        WCAG_NORMAL_TEXT,
    );
    let accent_fg = ensure_contrast(
        text,
        &[raised, panel, bg],
        &[muted_label, bg],
        WCAG_NORMAL_TEXT,
    );
    let tab_fg = ensure_contrast(
        muted_label,
        &[bg, panel, tab_bar_segmented],
        &[text, bg],
        WCAG_NORMAL_TEXT,
    );
    let tab_active_fg = ensure_contrast(text, &[bg, panel], &[bg], WCAG_NORMAL_TEXT);

    let primary_fg = ensure_contrast(on_action, &[accent], &[text, bg], WCAG_NORMAL_TEXT);
    let primary_hover = shift_preserving_contrast(accent, primary_fg, 0.08);
    let primary_active = shift_preserving_contrast(accent, primary_fg, 0.14);

    let secondary_hover = mix_oklab(raised, text, 0.07);
    let secondary_active = mix_oklab(raised, text, 0.13);
    let secondary_hover_fg = ensure_contrast(
        secondary_fg,
        &[secondary_hover, secondary_active],
        &[text, bg],
        WCAG_NORMAL_TEXT,
    );

    let danger_fg = ensure_contrast(on_danger, &[danger], &[text, bg], WCAG_NORMAL_TEXT);
    let danger_hover = mix_oklab(danger, danger_pressed, 0.5);
    let danger_hover_fg = ensure_contrast(
        danger_fg,
        &[danger_hover, danger_pressed],
        &[text, bg],
        WCAG_NORMAL_TEXT,
    );

    let success_fg = ensure_contrast(on_action, &[green], &[text, bg], WCAG_NORMAL_TEXT);
    let success_hover = shift_preserving_contrast(green, success_fg, 0.08);
    let success_active = shift_preserving_contrast(green, success_fg, 0.14);

    let warning_fg = ensure_contrast(on_action, &[yellow], &[text, bg], WCAG_NORMAL_TEXT);
    let warning_hover = shift_preserving_contrast(yellow, warning_fg, 0.08);
    let warning_active = shift_preserving_contrast(yellow, warning_fg, 0.14);

    let info_fg = ensure_contrast(on_action, &[blue], &[text, bg], WCAG_NORMAL_TEXT);
    let info_hover = shift_preserving_contrast(blue, info_fg, 0.08);
    let info_active = shift_preserving_contrast(blue, info_fg, 0.14);

    let (switch_track, switch_thumb) = switch_track_for(accent, palette);

    // Core surfaces & text (also drives Kbd, Checkbox labels/borders, Input, Tooltip).
    c.background = bg;
    c.foreground = text;
    c.popover = panel;
    c.popover_foreground = text;
    c.muted = raised;
    c.muted_foreground = muted_fg;
    c.accent = raised;
    c.accent_foreground = accent_fg;
    c.border = border;
    c.input = border;
    c.ring = accent;
    c.caret = accent;
    c.selection = accent.opacity(0.28);
    c.drag_border = accent.opacity(0.65);
    c.drop_target = accent.opacity(0.2);

    // Links.
    c.link = accent;
    c.link_hover = primary_hover;
    c.link_active = primary_active;

    // Semantic ramps & Buttons (Default, Primary, Secondary, Danger, Success, Warning, Info).
    c.primary = accent;
    c.primary_foreground = primary_fg;
    c.primary_hover = primary_hover;
    c.primary_active = primary_active;

    c.secondary = raised;
    c.secondary_foreground = secondary_hover_fg;
    c.secondary_hover = secondary_hover;
    c.secondary_active = secondary_active;

    c.danger = danger;
    c.danger_foreground = danger_hover_fg;
    c.danger_hover = danger_hover;
    c.danger_active = danger_pressed;

    c.success = green;
    c.success_foreground = success_fg;
    c.success_hover = success_hover;
    c.success_active = success_active;

    c.warning = yellow;
    c.warning_foreground = warning_fg;
    c.warning_hover = warning_hover;
    c.warning_active = warning_active;

    c.info = blue;
    c.info_foreground = info_fg;
    c.info_hover = info_hover;
    c.info_active = info_active;

    c.button = raised;
    c.button_foreground = secondary_hover_fg;
    c.button_hover = secondary_hover;
    c.button_active = secondary_active;

    c.button_primary = accent;
    c.button_primary_foreground = primary_fg;
    c.button_primary_hover = primary_hover;
    c.button_primary_active = primary_active;

    c.button_secondary = raised;
    c.button_secondary_foreground = secondary_hover_fg;
    c.button_secondary_hover = secondary_hover;
    c.button_secondary_active = secondary_active;

    c.button_danger = danger;
    c.button_danger_foreground = danger_hover_fg;
    c.button_danger_hover = danger_hover;
    c.button_danger_active = danger_pressed;

    c.button_success = green;
    c.button_success_foreground = success_fg;
    c.button_success_hover = success_hover;
    c.button_success_active = success_active;

    c.button_warning = yellow;
    c.button_warning_foreground = warning_fg;
    c.button_warning_hover = warning_hover;
    c.button_warning_active = warning_active;

    c.button_info = blue;
    c.button_info_foreground = info_fg;
    c.button_info_hover = info_hover;
    c.button_info_active = info_active;

    // Switch (Checkbox shares primary, primary_foreground, muted_foreground, input_background).
    c.switch = switch_track;
    c.switch_thumb = switch_thumb;

    // GroupBox.
    c.group_box = panel;
    c.group_box_foreground = text;

    // Sidebar.
    c.sidebar = panel;
    c.sidebar_foreground = text;
    c.sidebar_border = border;
    c.sidebar_accent = raised;
    c.sidebar_accent_foreground = accent_fg;
    c.sidebar_primary = accent;
    c.sidebar_primary_foreground = primary_fg;

    // Tabs & TabBar.
    c.tab = Hsla::transparent_black();
    c.tab_foreground = tab_fg;
    c.tab_active = panel;
    c.tab_active_foreground = tab_active_fg;
    c.tab_bar = bg;
    c.tab_bar_segmented = tab_bar_segmented;

    // Shared chrome & utility surfaces so no default colors stay stale.
    c.accordion = panel;
    c.progress_bar = accent;
    c.slider_bar = accent;
    c.slider_thumb = primary_fg;
    c.skeleton = raised;
    c.scrollbar = Hsla::transparent_black();
    c.scrollbar_thumb = outline.opacity(0.65);
    c.scrollbar_thumb_hover = outline;
    c.title_bar = panel;
    c.title_bar_border = border;
    c.status_bar = panel;
    c.status_bar_border = border;
    c.window_border = border;
    c.overlay = if palette.is_light {
        Hsla::black().opacity(0.08)
    } else {
        Hsla::black().opacity(0.35)
    };
    c.description_list_label = raised;
    c.description_list_label_foreground = muted_fg;

    c.list = panel;
    c.list_even = bg;
    c.list_head = bg;
    c.list_hover = raised;
    c.list_active = accent.opacity(0.18);
    c.list_active_border = accent.opacity(0.6);
    c.list_highlight_foreground = accent;

    c.table = panel;
    c.table_even = bg;
    c.table_head = bg;
    c.table_head_foreground = muted_fg;
    c.table_foot = bg;
    c.table_foot_foreground = muted_fg;
    c.table_hover = raised;
    c.table_active = accent.opacity(0.18);
    c.table_active_border = accent.opacity(0.6);
    c.table_row_border = border;

    // Base hue & chart tokens derived from the active Ozton palette.
    c.red = red;
    c.red_light = mix_oklab(bg, red, 0.8);
    c.green = green;
    c.green_light = mix_oklab(bg, green, 0.8);
    c.blue = blue;
    c.blue_light = mix_oklab(bg, blue, 0.8);
    c.yellow = yellow;
    c.yellow_light = mix_oklab(bg, yellow, 0.8);
    c.cyan = blue;
    c.cyan_light = mix_oklab(bg, blue, 0.8);
    let magenta = mix_oklab(red, blue, 0.5);
    c.magenta = magenta;
    c.magenta_light = mix_oklab(bg, magenta, 0.8);

    c.chart_1 = mix_oklab(blue, Hsla::white(), 0.4);
    c.chart_2 = mix_oklab(blue, Hsla::white(), 0.2);
    c.chart_3 = blue;
    c.chart_4 = mix_oklab(blue, Hsla::black(), 0.2);
    c.chart_5 = mix_oklab(blue, Hsla::black(), 0.4);
    c.chart_bullish = green;
    c.chart_bearish = red;
    c.chart_grid = border.opacity(0.6);

    c
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::theme::{Accent, ThemeCatalog, OZTON_THEME_ID};

    fn assert_min_contrast(label: &str, fg: Hsla, bg: Hsla, min: f64) {
        let ratio = contrast_ratio(fg, bg);
        assert!(
            ratio >= min,
            "{label}: contrast {ratio:.2} < {min:.2} (fg={fg:?}, bg={bg:?})"
        );
    }

    #[test]
    fn mapped_tokens_match_palette_and_meet_contrast_across_all_ozton_modes() {
        let mut catalog = ThemeCatalog::default();
        for light in [true, false] {
            for (accent, _) in Accent::ALL {
                let (is_light, colors) =
                    catalog.resolve(OZTON_THEME_ID, light, accent, &BTreeMap::new());
                let palette = colors.to_palette(is_light);
                let c = theme_colors_for(palette);
                let tokens = ThemeTokens::from(c);
                let label = format!("ozton light={is_light} accent={accent:?}");

                // Key surfaces match the resolved palette directly.
                assert_eq!(c.background, hsla(palette.bg), "{label} background");
                assert_eq!(c.popover, hsla(palette.panel), "{label} popover");
                assert_eq!(c.group_box, hsla(palette.panel), "{label} group_box");
                assert_eq!(c.sidebar, hsla(palette.panel), "{label} sidebar");
                assert_eq!(c.tab_bar, hsla(palette.bg), "{label} tab_bar");
                assert_eq!(c.tab_active, hsla(palette.panel), "{label} tab_active");
                assert_eq!(c.primary, hsla(palette.accent), "{label} primary");
                assert_eq!(c.button_primary, c.primary, "{label} button_primary");
                assert_eq!(c.ring, hsla(palette.accent), "{label} ring");

                // Resolved ThemeTokens mirror ThemeColor without drift.
                assert_eq!(tokens.button.color, c.button, "{label} tokens.button");
                assert_eq!(
                    tokens.button_primary.color, c.button_primary,
                    "{label} tokens.button_primary"
                );
                assert_eq!(
                    tokens.button_danger.color, c.button_danger,
                    "{label} tokens.button_danger"
                );
                assert_eq!(tokens.switch.color, c.switch, "{label} tokens.switch");
                assert_eq!(
                    tokens.switch_thumb.color, c.switch_thumb,
                    "{label} tokens.switch_thumb"
                );
                assert_eq!(
                    tokens.group_box.color, c.group_box,
                    "{label} tokens.group_box"
                );
                assert_eq!(tokens.sidebar.color, c.sidebar, "{label} tokens.sidebar");
                assert_eq!(
                    tokens.sidebar_accent.color, c.sidebar_accent,
                    "{label} tokens.sidebar_accent"
                );
                assert_eq!(tokens.tab_bar.color, c.tab_bar, "{label} tokens.tab_bar");
                assert_eq!(
                    tokens.tab_bar_segmented.color, c.tab_bar_segmented,
                    "{label} tokens.tab_bar_segmented"
                );
                assert_eq!(
                    tokens.tab_active.color, c.tab_active,
                    "{label} tokens.tab_active"
                );
                assert_eq!(tokens.accent.color, c.accent, "{label} tokens.accent");
                assert_eq!(tokens.muted.color, c.muted, "{label} tokens.muted");

                // Buttons contrast across rest, hover, and active.
                for (name, fg, bgs) in [
                    (
                        "default",
                        c.button_foreground,
                        [c.button, c.button_hover, c.button_active],
                    ),
                    (
                        "primary",
                        c.button_primary_foreground,
                        [
                            c.button_primary,
                            c.button_primary_hover,
                            c.button_primary_active,
                        ],
                    ),
                    (
                        "secondary",
                        c.button_secondary_foreground,
                        [
                            c.button_secondary,
                            c.button_secondary_hover,
                            c.button_secondary_active,
                        ],
                    ),
                    (
                        "danger",
                        c.button_danger_foreground,
                        [
                            c.button_danger,
                            c.button_danger_hover,
                            c.button_danger_active,
                        ],
                    ),
                    (
                        "success",
                        c.button_success_foreground,
                        [
                            c.button_success,
                            c.button_success_hover,
                            c.button_success_active,
                        ],
                    ),
                    (
                        "warning",
                        c.button_warning_foreground,
                        [
                            c.button_warning,
                            c.button_warning_hover,
                            c.button_warning_active,
                        ],
                    ),
                    (
                        "info",
                        c.button_info_foreground,
                        [c.button_info, c.button_info_hover, c.button_info_active],
                    ),
                ] {
                    for bg in bgs {
                        assert_min_contrast(&format!("{label} button.{name}"), fg, bg, 4.5);
                    }
                }

                // Switch thumb contrasts clearly on both checked and unchecked tracks.
                assert_min_contrast(
                    &format!("{label} switch thumb/primary"),
                    c.switch_thumb,
                    c.primary,
                    3.0,
                );
                assert_min_contrast(
                    &format!("{label} switch thumb/track"),
                    c.switch_thumb,
                    c.switch,
                    3.0,
                );
                assert_min_contrast(
                    &format!("{label} switch track/panel"),
                    c.switch,
                    c.popover,
                    3.0,
                );

                // GroupBox, Sidebar, Tabs, Menus, and Kbd contrast checks.
                assert_min_contrast(
                    &format!("{label} group_box"),
                    c.group_box_foreground,
                    c.group_box,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} group_box title"),
                    c.muted_foreground,
                    c.background,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} checkbox border"),
                    c.muted_foreground,
                    c.popover,
                    3.0,
                );
                assert_min_contrast(
                    &format!("{label} sidebar"),
                    c.sidebar_foreground,
                    c.sidebar,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} sidebar accent"),
                    c.sidebar_accent_foreground,
                    c.sidebar_accent,
                    4.5,
                );
                assert_min_contrast(&format!("{label} tab"), c.tab_foreground, c.tab_bar, 4.5);
                assert_ne!(
                    c.tab_bar_segmented, c.background,
                    "{label} segmented track separates from active pill background"
                );
                assert_min_contrast(
                    &format!("{label} tab segmented"),
                    c.tab_foreground,
                    c.tab_bar_segmented,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} tab active"),
                    c.tab_active_foreground,
                    c.tab_active,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} menu"),
                    c.popover_foreground,
                    c.popover,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} menu hover"),
                    c.accent_foreground,
                    c.accent,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} kbd filled"),
                    c.muted_foreground,
                    c.muted,
                    4.5,
                );
                assert_min_contrast(
                    &format!("{label} kbd outline"),
                    c.muted_foreground,
                    c.background,
                    4.5,
                );
            }
        }
    }

    #[test]
    fn mapped_tokens_meet_contrast_across_catppuccin_variants() {
        let mut catalog = ThemeCatalog::default();
        let catppuccin = catalog
            .get_or_load("catppuccin")
            .expect("catppuccin.toml must load")
            .clone();
        for variant in &catppuccin.variants {
            let mut selected = BTreeMap::new();
            selected.insert("catppuccin".to_owned(), variant.id.clone());
            let (is_light, colors) = catppuccin.resolve(
                variant.mode == crate::theme::VariantMode::Light,
                Accent::Gold,
                &selected,
            );
            let c = theme_colors_for(colors.to_palette(is_light));
            let label = format!("catppuccin/{}", variant.id);

            assert_min_contrast(
                &format!("{label} primary"),
                c.button_primary_foreground,
                c.button_primary,
                4.5,
            );
            assert_min_contrast(
                &format!("{label} danger"),
                c.button_danger_foreground,
                c.button_danger,
                4.5,
            );
            assert_min_contrast(
                &format!("{label} switch thumb/primary"),
                c.switch_thumb,
                c.primary,
                3.0,
            );
            assert_min_contrast(
                &format!("{label} switch thumb/track"),
                c.switch_thumb,
                c.switch,
                3.0,
            );
            assert_min_contrast(
                &format!("{label} kbd filled"),
                c.muted_foreground,
                c.muted,
                4.5,
            );
        }
    }

    #[test]
    fn apply_palette_clears_stale_gradient_tokens_and_restores_fonts() {
        let mut catalog = ThemeCatalog::default();
        let (_, dark_colors) =
            catalog.resolve(OZTON_THEME_ID, false, Accent::Gold, &BTreeMap::new());
        let (_, light_colors) =
            catalog.resolve(OZTON_THEME_ID, true, Accent::Cyan, &BTreeMap::new());

        let mut theme = Theme::default();
        apply_palette_to_theme(&mut theme, dark_colors.to_palette(false));
        theme.font_family = "StaleFont".into();
        theme.mono_font_family = "StaleMono".into();
        theme.tokens.button_primary.background = gpui::linear_gradient(
            90.,
            gpui::linear_color_stop(gpui::red(), 0.),
            gpui::linear_color_stop(gpui::blue(), 1.),
        );

        let light_palette = light_colors.to_palette(true);
        apply_palette_to_theme(&mut theme, light_palette);

        assert_eq!(theme.font_family.as_ref(), ui_font());
        assert_eq!(theme.mono_font_family.as_ref(), mono_font());
        assert_eq!(
            theme.tokens.button_primary.background,
            gpui::Background::from(theme.colors.button_primary)
        );
        assert_eq!(theme.tokens.sidebar.color, theme.colors.sidebar);
        assert_eq!(theme.tokens.tab_active.color, theme.colors.tab_active);
        assert_eq!(theme.colors.background, hsla(light_palette.bg));
        assert_eq!(theme.colors.primary, hsla(light_palette.accent));
    }
}
