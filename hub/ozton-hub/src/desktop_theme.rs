//! Native desktop styling from the Ozton Design Contract v2.1.
use eframe::egui as eg;
use eg::{Color32, RichText, Stroke, Vec2};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Accent {
    #[default]
    Override,
    Cyan,
    PushBack,
    HighStakes,
}

impl Accent {
    pub const ALL: [(Self, &'static str); 4] = [
        (Self::Override, "Override gold"),
        (Self::Cyan, "Classic cyan"),
        (Self::PushBack, "Push Back orange"),
        (Self::HighStakes, "High Stakes lime"),
    ];
}

pub const fn rgb(hex: u32) -> Color32 {
    Color32::from_rgb((hex >> 16) as u8, (hex >> 8) as u8, hex as u8)
}

#[derive(Clone, Copy)]
pub struct Palette {
    pub bg: Color32,
    pub panel: Color32,
    pub raised: Color32,
    pub border: Color32,
    pub text: Color32,
    pub dim: Color32,
    pub dimmer: Color32,
    pub accent: Color32,
    pub yellow: Color32,
    pub red: Color32,
    pub blue: Color32,
    pub green: Color32,
    pub deep: Color32,
    // v2.1 design contract semantic tokens
    pub on_action: Color32,
    pub muted: Color32,
    pub outline: Color32,
    pub danger: Color32,
    pub danger_pressed: Color32,
    pub on_danger: Color32,
}

impl Palette {
    pub fn new(light: bool, accent: Accent) -> Self {
        let accent = rgb(match (light, accent) {
            (false, Accent::Override) => 0xF5C518,
            (true, Accent::Override) => 0x7C6100,
            (false, Accent::Cyan) => 0x53CCE9,
            (true, Accent::Cyan) => 0x076C85,
            (false, Accent::PushBack) => 0xF39A3B,
            (true, Accent::PushBack) => 0x9D5100,
            (false, Accent::HighStakes) => 0xBFF03C,
            (true, Accent::HighStakes) => 0x506E01,
        });
        if light {
            Self {
                bg: rgb(0xE5E8ED),
                panel: rgb(0xFBFCFD),
                raised: rgb(0xEDF0F4),
                border: rgb(0xBDC4CE),
                text: rgb(0x12151A),
                dim: rgb(0x515864),
                dimmer: rgb(0x727A87),
                accent,
                yellow: rgb(0x796103),
                red: rgb(0xC8111C),
                blue: rgb(0x0D50FB),
                green: rgb(0x1E732C),
                deep: rgb(0xD3D8E0),
                on_action: Color32::WHITE,
                muted: rgb(0x515864),
                outline: rgb(0x6E737E),
                danger: rgb(0xA81924),
                danger_pressed: rgb(0x791020),
                on_danger: rgb(0xFBFCFD),
            }
        } else {
            Self {
                bg: rgb(0x121317),
                panel: rgb(0x1B1D22),
                raised: rgb(0x22242A),
                border: rgb(0x3A3C43),
                text: rgb(0xECECEE),
                dim: rgb(0x8B8D95),
                dimmer: rgb(0x62646B),
                accent,
                yellow: rgb(0xEBC328),
                red: rgb(0xE0414A),
                blue: rgb(0x4D7BF0),
                green: rgb(0x4FBF62),
                deep: rgb(0x0C0D10),
                on_action: rgb(0x121317),
                muted: rgb(0xB7BAC4),
                outline: rgb(0x848894),
                danger: rgb(0xFF969A),
                danger_pressed: rgb(0xFFCBCF),
                on_danger: rgb(0x1B1D22),
            }
        }
    }

    pub fn from_ui(ui: &eg::Ui) -> Self {
        let v = ui.visuals();
        let mut palette = Self::new(!v.dark_mode, Accent::Override);
        palette.accent = v.hyperlink_color;
        palette
    }

    pub fn from_ui_context(ctx: &eg::Context) -> Self {
        let style = ctx.style();
        let mut palette = Self::new(!style.visuals.dark_mode, Accent::Override);
        palette.accent = style.visuals.hyperlink_color;
        palette
    }
}

pub fn display_font(size: f32) -> eg::FontId {
    eg::FontId::new(size, eg::FontFamily::Name("display".into()))
}

pub fn install_fonts(ctx: &eg::Context) {
    let mut fonts = eg::FontDefinitions::default();
    let name = "override-pixel".to_owned();
    fonts.font_data.insert(
        name.clone(),
        eg::FontData::from_static(include_bytes!("../assets/OverridePixel.ttf")).into(),
    );
    // Reserve the pixel typeface for brand headers, eyebrows, and KPI readouts
    // while keeping crisp sans/monospace fonts for dense telemetry and code.
    fonts
        .families
        .insert(eg::FontFamily::Name("display".into()), vec![name]);
    ctx.set_fonts(fonts);
}

pub fn apply(ctx: &eg::Context, light: bool, accent: Accent) {
    let p = Palette::new(light, accent);
    let mut style = (*ctx.style()).clone();
    let mut v = if light {
        eg::Visuals::light()
    } else {
        eg::Visuals::dark()
    };
    v.panel_fill = p.bg;
    v.window_fill = p.panel;
    v.extreme_bg_color = p.deep;
    v.faint_bg_color = p.raised;
    v.code_bg_color = p.deep;
    v.hyperlink_color = p.accent;
    v.warn_fg_color = p.yellow;
    v.error_fg_color = p.red;
    v.window_stroke = Stroke::new(1.0_f32, p.border);
    v.window_corner_radius = eg::CornerRadius::same(6);
    v.menu_corner_radius = eg::CornerRadius::same(6);
    v.selection.bg_fill = p.panel.lerp_to_gamma(p.accent, 0.22);
    v.selection.stroke = Stroke::new(1.0_f32, p.accent);
    for (widget, fill, line, fg) in [
        (&mut v.widgets.noninteractive, p.panel, p.border, p.text),
        (&mut v.widgets.inactive, p.raised, p.border, p.text),
        (
            &mut v.widgets.hovered,
            p.raised.lerp_to_gamma(p.accent, 0.11),
            p.accent,
            p.text,
        ),
        (
            &mut v.widgets.active,
            p.panel.lerp_to_gamma(p.accent, 0.20),
            p.accent,
            p.text,
        ),
        (&mut v.widgets.open, p.panel, p.accent, p.text),
    ] {
        widget.bg_fill = fill;
        widget.weak_bg_fill = fill;
        widget.bg_stroke = Stroke::new(1.0_f32, line);
        widget.fg_stroke = Stroke::new(1.0_f32, fg);
        widget.corner_radius = eg::CornerRadius::same(6);
        widget.expansion = 0.0;
    }
    style.visuals = v;
    style.spacing.item_spacing = Vec2::new(8.0, 6.0);
    style.spacing.button_padding = Vec2::new(10.0, 5.0);
    style.spacing.interact_size = Vec2::new(32.0, 32.0);
    style.spacing.indent = 16.0;
    style.spacing.slider_width = 195.0;
    style.spacing.window_margin = eg::Margin::same(14);
    for (kind, size) in [
        (eg::TextStyle::Heading, 19.0),
        (eg::TextStyle::Body, 14.0),
        (eg::TextStyle::Button, 13.5),
        (eg::TextStyle::Small, 11.5),
    ] {
        style
            .text_styles
            .insert(kind, eg::FontId::proportional(size));
    }
    style
        .text_styles
        .insert(eg::TextStyle::Monospace, eg::FontId::monospace(12.5));
    ctx.set_style(style);
}

pub fn panel(ui: &eg::Ui) -> eg::Frame {
    let p = Palette::from_ui(ui);
    eg::Frame::new()
        .fill(p.panel)
        .stroke(Stroke::new(1.0_f32, p.border))
        .inner_margin(eg::Margin::same(12))
}

pub fn eyebrow(ui: &mut eg::Ui, text: &str) {
    ui.label(
        RichText::new(text.to_uppercase())
            .font(display_font(11.5))
            .color(Palette::from_ui(ui).accent),
    );
}

pub fn section(ui: &mut eg::Ui, title: &str, detail: &str) {
    ui.label(RichText::new(title).size(22.0).strong());
    if !detail.is_empty() {
        ui.label(RichText::new(detail).color(Palette::from_ui(ui).dim));
    }
    ui.add_space(6.0);
}

pub fn primary(ui: &mut eg::Ui, label: &str) -> eg::Response {
    v2_button(ui, label, ButtonVariant::Primary)
}

pub fn tabs(ui: &mut eg::Ui, selected: &mut usize, names: &[&str]) -> bool {
    let mut changed = false;
    ui.horizontal_wrapped(|ui| {
        for (index, name) in names.iter().enumerate() {
            changed |= ui.selectable_value(selected, index, *name).changed();
        }
    });
    changed
}

pub fn metric(ui: &mut eg::Ui, label: &str, value: &str, color: Color32) {
    panel(ui).show(ui, |ui| {
        ui.vertical(|ui| {
            ui.set_min_width(104.0);
            eyebrow(ui, label);
            ui.label(RichText::new(value).font(display_font(22.0)).color(color));
        });
    });
}

pub fn compact_metric(ui: &mut eg::Ui, label: &str, value: &str, color: Color32) {
    let p = Palette::from_ui(ui);
    eg::Frame::new()
        .fill(p.raised)
        .stroke(Stroke::new(1.0_f32, p.border))
        .corner_radius(eg::CornerRadius::same(4))
        .inner_margin(eg::Margin::symmetric(9, 6))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.vertical(|ui| {
                ui.label(RichText::new(label).size(11.0).color(p.dim));
                ui.label(
                    RichText::new(value)
                        .size(15.0)
                        .monospace()
                        .strong()
                        .color(color),
                );
            });
        });
}

/// The 18 vertices of design/mark.svg in path order. One indexed mesh avoids
/// antialiasing seams across the diagonal and preserves both inner bevels.
pub fn hub_mark(ui: &mut eg::Ui) {
    const PATH: [(u8, u8); 18] = [
        (16, 2),
        (48, 2),
        (59, 13),
        (22, 50),
        (43, 50),
        (50, 43),
        (50, 31),
        (62, 19),
        (62, 48),
        (48, 62),
        (16, 62),
        (5, 51),
        (42, 14),
        (21, 14),
        (14, 21),
        (14, 33),
        (2, 45),
        (2, 16),
    ];
    let (tile, response) = ui.allocate_exact_size(Vec2::splat(32.0), eg::Sense::hover());
    response.on_hover_text("Ozton Hub");
    ui.painter().rect_filled(tile, 6.0, rgb(0x121317));
    let rect = tile.shrink(4.0);
    let mut mesh = eg::Mesh::default();
    for (x, y) in PATH {
        mesh.colored_vertex(
            rect.min + Vec2::new(x.into(), y.into()) * (rect.width() / 64.0),
            rgb(0xF5C518),
        );
    }
    mesh.indices.extend_from_slice(&[
        17, 14, 15, 17, 15, 16, 17, 0, 13, 17, 13, 14, 0, 1, 12, 0, 12, 13, 1, 2, 12, 12, 2, 3, 12,
        3, 11, 11, 3, 10, 3, 4, 9, 3, 9, 10, 4, 5, 8, 4, 8, 9, 5, 6, 7, 5, 7, 8,
    ]);
    ui.painter().add(mesh);
}

/// sRGB channel blend per Ozton Design Contract v2.1 §05 (8% hover, 14% press).
pub fn blend_srgb(base: Color32, tint: Color32, factor: f32) -> Color32 {
    let f = factor.clamp(0.0, 1.0);
    let mix = |a: u8, b: u8| ((a as f32) * (1.0 - f) + (b as f32) * f).round() as u8;
    Color32::from_rgb(
        mix(base.r(), tint.r()),
        mix(base.g(), tint.g()),
        mix(base.b(), tint.b()),
    )
}

/// v2.1 desktop primary / secondary / quiet / danger button (32 px height, 6 px radius).
pub fn v2_button(ui: &mut eg::Ui, label: &str, variant: ButtonVariant) -> eg::Response {
    let p = Palette::from_ui(ui);
    let (fill, fg, stroke) = match variant {
        ButtonVariant::Primary => (p.accent, p.on_action, Stroke::new(1.0_f32, p.accent)),
        ButtonVariant::Secondary => (p.raised, p.text, Stroke::new(1.0_f32, p.outline)),
        ButtonVariant::Quiet => (Color32::TRANSPARENT, p.text, Stroke::NONE),
        ButtonVariant::Danger => (
            Color32::TRANSPARENT,
            p.danger,
            Stroke::new(1.0_f32, p.danger),
        ),
    };
    let base = if fill == Color32::TRANSPARENT {
        p.panel
    } else {
        fill
    };
    let active_fg = if variant == ButtonVariant::Danger {
        p.danger_pressed
    } else {
        fg
    };
    let _ = p.on_danger;
    ui.scope(|ui| {
        let w = &mut ui.visuals_mut().widgets;
        w.inactive.weak_bg_fill = fill;
        w.inactive.bg_fill = fill;
        w.hovered.weak_bg_fill = match variant {
            ButtonVariant::Primary => blend_srgb(p.accent, rgb(0x121317), 0.08),
            _ => blend_srgb(base, fg, 0.08),
        };
        w.active.weak_bg_fill = match variant {
            ButtonVariant::Primary => blend_srgb(p.accent, rgb(0x121317), 0.14),
            _ => blend_srgb(base, active_fg, 0.14),
        };
        ui.add(
            eg::Button::new(RichText::new(label).size(14.0).strong().color(fg))
                .stroke(stroke)
                .corner_radius(eg::CornerRadius::same(6))
                .min_size(Vec2::new(72.0, 32.0)),
        )
    })
    .inner
}

#[allow(dead_code)]
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ButtonVariant {
    Primary,
    Secondary,
    Quiet,
    Danger,
}

/// v2.1 Inspector section eyebrow (`12 px` semibold muted) + key/value row with 1 px divider.
pub fn inspector_eyebrow(ui: &mut eg::Ui, text: &str) {
    let p = Palette::from_ui(ui);
    ui.label(RichText::new(text).size(11.5).strong().color(p.muted));
    ui.add_space(4.0);
}

pub fn inspector_row(ui: &mut eg::Ui, label: &str, value: &str, available: bool) {
    let p = Palette::from_ui(ui);
    ui.horizontal(|ui| {
        ui.set_min_height(30.0);
        ui.label(RichText::new(label).size(14.0).color(p.muted));
        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
            ui.label(
                RichText::new(value)
                    .size(14.5)
                    .monospace()
                    .color(if available { p.text } else { p.dim }),
            );
        });
    });
    let rect = ui.available_rect_before_wrap();
    let y = rect.min.y;
    ui.painter().line_segment(
        [eg::pos2(rect.min.x, y), eg::pos2(rect.max.x, y)],
        Stroke::new(1.0_f32, p.border),
    );
    ui.add_space(4.0);
}

pub fn inspector_control_row(ui: &mut eg::Ui, label: &str, add_control: impl FnOnce(&mut eg::Ui)) {
    let p = Palette::from_ui(ui);
    ui.horizontal(|ui| {
        ui.set_min_height(30.0);
        ui.label(RichText::new(label).size(14.0).color(p.muted));
        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
            add_control(ui);
        });
    });
    let rect = ui.available_rect_before_wrap();
    let y = rect.min.y;
    ui.painter().line_segment(
        [eg::pos2(rect.min.x, y), eg::pos2(rect.max.x, y)],
        Stroke::new(1.0_f32, p.border),
    );
    ui.add_space(4.0);
}

/// Responsive breakpoint rules from Ozton Design Contract v2.1 §06.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ResponsiveLayout {
    pub workspace_tabs: bool,
    pub show_inspector: bool,
    pub inspector_overlay: bool,
}

pub fn responsive_layout(client_width: f32) -> ResponsiveLayout {
    if client_width >= 1010.0 {
        ResponsiveLayout {
            workspace_tabs: true,
            show_inspector: true,
            inspector_overlay: false,
        }
    } else if client_width >= 769.0 {
        ResponsiveLayout {
            workspace_tabs: false,
            show_inspector: true,
            inspector_overlay: false,
        }
    } else {
        ResponsiveLayout {
            workspace_tabs: false,
            show_inspector: false,
            inspector_overlay: true,
        }
    }
}
