//! Native desktop styling from the Ozton Design Contract v2.1.
use std::sync::OnceLock;

use gpui::{div, prelude::*, rgb, App, Rgba};
use serde::{Deserialize, Serialize};

use crate::Form;

static UI_FONT: OnceLock<String> = OnceLock::new();
static MONO_FONT: OnceLock<String> = OnceLock::new();

pub fn init_fonts(cx: &App) {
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
            "Geist",
            "Inter",
            "SF Pro Text",
            "Segoe UI",
            "Noto Sans",
            "Liberation Sans",
        ],
        ".SystemUIFont",
    ));
    let _ = MONO_FONT.set(pick(
        &[
            "Geist Mono",
            "JetBrains Mono",
            "JetBrainsMono Nerd Font Mono",
            "CaskaydiaCove Nerd Font Mono",
            "SF Mono",
            "Cascadia Mono",
            "Liberation Mono",
        ],
        "monospace",
    ));
}

pub fn apply_fonts(cx: &mut App) {
    let ui = ui_font();
    let mono = mono_font();
    let theme = gpui_component::Theme::global_mut(cx);
    theme.font_family = ui.into();
    theme.mono_font_family = mono.into();
}

pub fn ui_font() -> &'static str {
    UI_FONT.get().map_or("Geist", String::as_str)
}

pub fn mono_font() -> &'static str {
    MONO_FONT.get().map_or("Geist Mono", String::as_str)
}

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

#[derive(Clone, Copy)]
pub struct Palette {
    pub bg: Rgba,
    pub panel: Rgba,
    pub raised: Rgba,
    pub border: Rgba,
    pub text: Rgba,
    pub dim: Rgba,
    pub dimmer: Rgba,
    pub accent: Rgba,
    pub yellow: Rgba,
    pub red: Rgba,
    pub blue: Rgba,
    pub green: Rgba,
    pub deep: Rgba,
    // v2.1 design contract semantic tokens
    pub on_action: Rgba,
    pub muted: Rgba,
    pub outline: Rgba,
    pub danger: Rgba,
    pub danger_pressed: Rgba,
    pub on_danger: Rgba,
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
                on_action: rgb(0xffffff),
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
}
pub fn eyebrow(ui: &mut Form, text: &str) {
    ui.colored_label(ui.p.accent, text.to_uppercase())
}
pub fn section(ui: &mut Form, title: &str, detail: &str) {
    ui.heading(title);
    ui.weak(detail)
}
pub fn tabs(ui: &mut Form, selected: &mut usize, names: &[&str]) -> bool {
    let old = *selected;
    ui.row(|ui| {
        for (i, title) in names.iter().enumerate() {
            ui.choice(selected, i, title);
        }
    });
    *selected != old
}
pub fn metric(ui: &mut Form, label: &str, value: &str, color: Rgba) {
    ui.row(|ui| {
        ui.weak(label);
        ui.colored_label(color, value)
    });
}
pub use metric as compact_metric;
pub fn inspector_row(ui: &mut Form, label: &str, value: &str, available: bool) {
    ui.push(
        div()
            .flex()
            .w_full()
            .items_center()
            .justify_between()
            .child(div().text_color(ui.p.muted).child(label.to_string()))
            .child(
                div()
                    .font_family(mono_font())
                    .text_color(if available { ui.p.text } else { ui.p.dim })
                    .child(value.to_owned()),
            ),
    );
}
pub fn inspector_control_row(ui: &mut Form, label: &str, body: impl FnOnce(&mut Form)) {
    ui.row(|ui| {
        ui.weak(label);
        body(ui);
    });
}

#[derive(Debug)]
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
