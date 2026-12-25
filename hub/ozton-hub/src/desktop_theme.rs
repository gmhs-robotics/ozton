//! Native desktop styling with on-demand TOML theme definitions.
pub(crate) mod colors;
pub(crate) mod store;
mod sync;

pub use colors::{format_hex, parse_hex, ThemeColors};
use gpui::{div, prelude::*, px, rems, Pixels, Rems, Rgba};
use serde::{Deserialize, Serialize};
pub use store::{ThemeAccents, ThemeCatalog, ThemeDef, VariantMode, OZTON_THEME_ID};
pub use sync::{apply_fonts, init_fonts, mono_font, sync_gpui_theme, ui_font};

use crate::Form;

const BASE_REM_PX: f32 = 16.0;

pub(crate) fn ui_rem_size(scale: f32) -> Pixels {
    px(BASE_REM_PX * scale)
}

/// Express a design dimension at 100% as a scalable GPUI length.
pub(crate) fn ui_px(value: f32) -> Rems {
    rems(value / BASE_REM_PX)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ColorScheme {
    System,
    Light,
    #[default]
    Dark,
}

impl ColorScheme {
    pub const ALL: [(Self, &'static str); 3] = [
        (Self::System, "System"),
        (Self::Light, "Light"),
        (Self::Dark, "Dark"),
    ];

    pub const fn prefers_light(self, system_light: bool) -> bool {
        match self {
            Self::System => system_light,
            Self::Light => true,
            Self::Dark => false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Accent {
    #[default]
    #[serde(alias = "Override")]
    Gold,
    Cyan,
    PushBack,
    HighStakes,
}

impl Accent {
    pub const ALL: [(Self, &'static str); 4] = [
        (Self::Gold, "Gold"),
        (Self::Cyan, "Classic cyan"),
        (Self::PushBack, "Push Back orange"),
        (Self::HighStakes, "High Stakes lime"),
    ];

    pub const fn key(self) -> &'static str {
        match self {
            Self::Gold => "override",
            Self::Cyan => "cyan",
            Self::PushBack => "pushback",
            Self::HighStakes => "highstakes",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Palette {
    pub is_light: bool,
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

pub fn eyebrow(ui: &mut Form, text: &str) {
    ui.colored_label(ui.p.accent, text.to_uppercase())
}
pub fn section(ui: &mut Form, title: &str, detail: &str) {
    ui.heading(title);
    ui.weak(detail)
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

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::{colors::contrast_ratio, *};

    #[test]
    fn bundled_toml_themes_load_and_meet_contrast_targets() {
        let mut catalog = ThemeCatalog::default();
        let ozton = catalog
            .get_or_load(OZTON_THEME_ID)
            .expect("ozton.toml must load")
            .clone();
        assert!(ozton.builtin);
        assert!(ozton.light.is_some() && ozton.dark.is_some());

        for (accent, _) in Accent::ALL {
            let (is_light, light) = ozton.resolve(true, accent, &BTreeMap::new());
            assert!(is_light);
            assert!(contrast_ratio(light.text, light.panel) >= 12.0);
            assert!(contrast_ratio(light.dim, light.panel) >= 4.5);
            assert!(contrast_ratio(light.outline, light.panel) >= 3.0);
            assert!(
                contrast_ratio(light.on_action, light.accent) >= 4.5,
                "ozton light {accent:?} on_action/accent too low"
            );
            assert!(
                contrast_ratio(light.accent, light.panel) >= 4.5,
                "ozton light {accent:?} accent/panel too low"
            );
        }

        let catppuccin = catalog
            .get_or_load("catppuccin")
            .expect("catppuccin.toml must load")
            .clone();
        assert!(catppuccin.builtin);
        assert_eq!(catppuccin.variants.len(), 4);
        for var in &catppuccin.variants {
            let c = var.colors;
            assert!(contrast_ratio(c.text, c.panel) >= 4.5, "{} text", var.id);
            assert!(contrast_ratio(c.dim, c.panel) >= 4.5, "{} dim", var.id);
            assert!(
                contrast_ratio(c.outline, c.panel) >= 3.0,
                "{} outline: {:.2}",
                var.id,
                contrast_ratio(c.outline, c.panel)
            );
            assert!(
                contrast_ratio(c.on_action, c.accent) >= 4.5,
                "{} on_action/accent",
                var.id
            );
            assert!(
                contrast_ratio(c.danger, c.panel) >= 4.0,
                "{} danger",
                var.id
            );
        }
    }

    #[test]
    fn custom_toml_import_supports_partial_and_roundtrips() {
        let base_light = ThemeColors::fallback(true);
        let base_dark = ThemeColors::fallback(false);
        let parsed = ThemeDef::from_toml(
            r##"
name = "Nord Drift"

[dark]
bg = "#2e3440"
accent = "#88c0d0"
"##,
            None,
            base_light,
            base_dark,
        )
        .unwrap();
        assert_eq!(parsed.id, "nord-drift");
        assert!(parsed.light.is_none());
        let dark = parsed.dark.unwrap();
        assert_eq!(dark.bg, 0x2E3440);
        assert_eq!(dark.accent, 0x88C0D0);
        assert_eq!(dark.text, base_dark.text);

        let exported = parsed.to_toml().unwrap();
        let roundtrip = ThemeDef::from_toml(&exported, None, base_light, base_dark).unwrap();
        assert_eq!(roundtrip.dark, parsed.dark);
    }

    #[test]
    fn custom_toml_rejects_empty_or_invalid_hex() {
        let base_l = ThemeColors::fallback(true);
        let base_d = ThemeColors::fallback(false);
        assert!(ThemeDef::from_toml(r#"name = "Empty""#, None, base_l, base_d).is_err());
        assert!(ThemeDef::from_toml(
            r#"
name = "Bad"
[dark]
bg = "not-hex"
"#,
            None,
            base_l,
            base_d
        )
        .is_err());
    }
}
