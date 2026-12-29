use gpui::Hsla;
use gpui_component::ThemeColor;

use super::Palette;

mod contrast;
use contrast::{
    ensure_contrast, hsla, mix_oklab, shift_preserving_contrast, switch_track_for, WCAG_NORMAL_TEXT,
};

pub(super) fn theme_colors_for(palette: Palette) -> ThemeColor {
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
