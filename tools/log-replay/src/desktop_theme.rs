//! Native desktop styling based on the existing Vsim 2 visual language.
use eg::{Color32, RichText, Stroke, Vec2};
use egui_macroquad::egui as eg;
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
        widget.corner_radius = eg::CornerRadius::same(4);
        widget.expansion = 0.0;
    }
    style.visuals = v;
    style.spacing.item_spacing = Vec2::new(8.0, 7.0);
    style.spacing.button_padding = Vec2::new(10.0, 5.0);
    style.spacing.interact_size = Vec2::new(34.0, 27.0);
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
        .corner_radius(eg::CornerRadius::same(6))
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
    ui.label(RichText::new(title.to_uppercase()).font(display_font(26.0)));
    if !detail.is_empty() {
        ui.label(RichText::new(detail).color(Palette::from_ui(ui).dim));
    }
    ui.add_space(6.0);
}

pub fn tile(ui: &mut eg::Ui, text: &str, active: bool) -> eg::Response {
    let p = Palette::from_ui(ui);
    let response = ui.add_sized(
        [ui.available_width(), 34.0],
        eg::Button::new(RichText::new(text.to_uppercase()).color(if active {
            p.accent
        } else {
            p.text
        }))
        .selected(active)
        .truncate(),
    );
    if active || response.hovered() || response.has_focus() {
        let rail =
            eg::Rect::from_min_size(response.rect.min, Vec2::new(4.0, response.rect.height()));
        ui.painter().rect_filled(rail, 0.0, p.accent);
    }
    response
}

pub fn primary(ui: &mut eg::Ui, label: &str) -> eg::Response {
    let p = Palette::from_ui(ui);
    let ink = if ui.visuals().dark_mode {
        rgb(0x121317)
    } else {
        Color32::WHITE
    };
    ui.scope(|ui| {
        let widgets = &mut ui.visuals_mut().widgets;
        widgets.inactive.weak_bg_fill = p.accent;
        widgets.hovered.weak_bg_fill = p.accent.lerp_to_gamma(ink, 0.13);
        widgets.active.weak_bg_fill = p.accent.lerp_to_gamma(ink, 0.23);
        ui.add(
            eg::Button::new(RichText::new(label.to_uppercase()).color(ink))
                .stroke(Stroke::new(1.0_f32, p.accent))
                .min_size(Vec2::new(0.0, 32.0)),
        )
    })
    .inner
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

pub fn scene_color(c: Color32) -> macroquad::prelude::Color {
    macroquad::prelude::Color::from_rgba(c.r(), c.g(), c.b(), 255)
}
