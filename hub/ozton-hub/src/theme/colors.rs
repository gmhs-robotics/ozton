//! Serializable theme color definitions, hex conversion, and contrast checks.
use gpui::{rgb, Rgba};
use serde::{Deserialize, Serialize, Serializer};

use super::Palette;

/// Parses `#RRGGBB`, `RRGGBB`, or `#RGB` into a packed `0xRRGGBB` value.
pub fn parse_hex(input: &str) -> Result<u32, String> {
    let raw = input.trim().trim_start_matches('#');
    match raw.len() {
        3 => {
            let mut value = 0u32;
            for ch in raw.chars() {
                let digit = ch
                    .to_digit(16)
                    .ok_or_else(|| format!("invalid hex color '{input}'"))?;
                value = (value << 8) | (digit * 17);
            }
            Ok(value)
        }
        6 => u32::from_str_radix(raw, 16).map_err(|_| format!("invalid hex color '{input}'")),
        _ => Err(format!("expected #RRGGBB hex color, got '{input}'")),
    }
}

pub fn format_hex(color: u32) -> String {
    format!("#{:06X}", color & 0x00FF_FFFF)
}

pub fn mix_rgb(a: u32, b: u32, t: f32) -> u32 {
    let t = t.clamp(0.0, 1.0);
    let ch = |shift: u32| {
        let ca = ((a >> shift) & 0xFF) as f32;
        let cb = ((b >> shift) & 0xFF) as f32;
        (ca + (cb - ca) * t).round().clamp(0.0, 255.0) as u32
    };
    (ch(16) << 16) | (ch(8) << 8) | ch(0)
}

#[cfg(test)]
pub fn relative_luminance(color: u32) -> f64 {
    let channel = |shift: u32| {
        let c = ((color >> shift) & 0xFF) as f64 / 255.0;
        if c <= 0.03928 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    };
    0.2126 * channel(16) + 0.7152 * channel(8) + 0.0722 * channel(0)
}

#[cfg(test)]
pub fn contrast_ratio(a: u32, b: u32) -> f64 {
    let la = relative_luminance(a);
    let lb = relative_luminance(b);
    let (hi, lo) = if la >= lb { (la, lb) } else { (lb, la) };
    (hi + 0.05) / (lo + 0.05)
}

/// Complete semantic color set for a single theme polarity (light or dark).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThemeColors {
    pub bg: u32,
    pub panel: u32,
    pub raised: u32,
    pub deep: u32,
    pub border: u32,
    pub outline: u32,
    pub text: u32,
    pub muted: u32,
    pub dim: u32,
    pub dimmer: u32,
    pub accent: u32,
    pub on_action: u32,
    pub danger: u32,
    pub danger_pressed: u32,
    pub on_danger: u32,
    pub yellow: u32,
    pub red: u32,
    pub blue: u32,
    pub green: u32,
}

impl ThemeColors {
    pub const FIELDS: [(&'static str, &'static str); 19] = [
        ("bg", "Window background"),
        ("panel", "Panel & sidebar"),
        ("raised", "Raised control"),
        ("deep", "Viewport canvas"),
        ("border", "Border hairline"),
        ("outline", "Control outline"),
        ("text", "Primary text"),
        ("muted", "Secondary label"),
        ("dim", "Dim hint text"),
        ("dimmer", "Decorative text"),
        ("accent", "Accent"),
        ("on_action", "Text on accent"),
        ("danger", "Danger"),
        ("danger_pressed", "Danger pressed"),
        ("on_danger", "Text on danger"),
        ("yellow", "Yellow"),
        ("red", "Red"),
        ("blue", "Blue"),
        ("green", "Green"),
    ];

    /// Minimal fallback used only when a partial theme is loaded without `ozton.toml`.
    pub const fn fallback(is_light: bool) -> Self {
        if is_light {
            Self {
                bg: 0xF5F5F5,
                panel: 0xFFFFFF,
                raised: 0xF0F0F0,
                deep: 0xE5E5E5,
                border: 0xD4D4D4,
                outline: 0x737373,
                text: 0x171717,
                muted: 0x404040,
                dim: 0x525252,
                dimmer: 0x737373,
                accent: 0x2563EB,
                on_action: 0xFFFFFF,
                danger: 0xB91C1C,
                danger_pressed: 0x991B1B,
                on_danger: 0xFFFFFF,
                yellow: 0xA16207,
                red: 0xB91C1C,
                blue: 0x2563EB,
                green: 0x15803D,
            }
        } else {
            Self {
                bg: 0x171717,
                panel: 0x1F1F1F,
                raised: 0x262626,
                deep: 0x0A0A0A,
                border: 0x404040,
                outline: 0x737373,
                text: 0xF5F5F5,
                muted: 0xD4D4D4,
                dim: 0xA3A3A3,
                dimmer: 0x737373,
                accent: 0x60A5FA,
                on_action: 0x171717,
                danger: 0xFCA5A5,
                danger_pressed: 0xFECACA,
                on_danger: 0x171717,
                yellow: 0xFDE047,
                red: 0xF87171,
                blue: 0x60A5FA,
                green: 0x4ADE80,
            }
        }
    }

    pub fn get(&self, key: &str) -> u32 {
        match key {
            "bg" => self.bg,
            "panel" => self.panel,
            "raised" => self.raised,
            "deep" => self.deep,
            "border" => self.border,
            "outline" => self.outline,
            "text" => self.text,
            "muted" => self.muted,
            "dim" => self.dim,
            "dimmer" => self.dimmer,
            "accent" => self.accent,
            "on_action" => self.on_action,
            "danger" => self.danger,
            "danger_pressed" => self.danger_pressed,
            "on_danger" => self.on_danger,
            "yellow" => self.yellow,
            "red" => self.red,
            "blue" => self.blue,
            "green" => self.green,
            _ => self.text,
        }
    }

    pub fn set(&mut self, key: &str, value: u32) {
        let slot = match key {
            "bg" => &mut self.bg,
            "panel" => &mut self.panel,
            "raised" => &mut self.raised,
            "deep" => &mut self.deep,
            "border" => &mut self.border,
            "outline" => &mut self.outline,
            "text" => &mut self.text,
            "muted" => &mut self.muted,
            "dim" => &mut self.dim,
            "dimmer" => &mut self.dimmer,
            "accent" => &mut self.accent,
            "on_action" => &mut self.on_action,
            "danger" => &mut self.danger,
            "danger_pressed" => &mut self.danger_pressed,
            "on_danger" => &mut self.on_danger,
            "yellow" => &mut self.yellow,
            "red" => &mut self.red,
            "blue" => &mut self.blue,
            "green" => &mut self.green,
            _ => return,
        };
        *slot = value & 0x00FF_FFFF;
    }

    pub fn to_palette(self, is_light: bool) -> Palette {
        Palette {
            is_light,
            bg: rgb(self.bg),
            panel: rgb(self.panel),
            raised: rgb(self.raised),
            border: rgb(self.border),
            text: rgb(self.text),
            dim: rgb(self.dim),
            dimmer: rgb(self.dimmer),
            accent: rgb(self.accent),
            yellow: rgb(self.yellow),
            red: rgb(self.red),
            blue: rgb(self.blue),
            green: rgb(self.green),
            deep: rgb(self.deep),
            on_action: rgb(self.on_action),
            muted: rgb(self.muted),
            outline: rgb(self.outline),
            danger: rgb(self.danger),
            danger_pressed: rgb(self.danger_pressed),
            on_danger: rgb(self.on_danger),
        }
    }

    /// Two-stop swatch gradient for theme preview orbs.
    pub fn swatch_stops(self, is_light: bool) -> (Rgba, Rgba) {
        if is_light {
            (
                rgb(mix_rgb(self.accent, 0xFFFFFF, 0.25)),
                rgb(mix_rgb(self.panel, self.deep, 0.35)),
            )
        } else {
            (
                rgb(mix_rgb(self.accent, self.text, 0.15)),
                rgb(mix_rgb(self.deep, self.bg, 0.5)),
            )
        }
    }

    pub fn merge_partial(self, partial: &PartialThemeColors) -> Result<Self, String> {
        let mut out = self;
        for (key, value) in partial.iter_present() {
            out.set(key, parse_hex(value)?);
        }
        Ok(out)
    }

    pub fn to_partial(self) -> PartialThemeColors {
        PartialThemeColors {
            bg: Some(format_hex(self.bg)),
            panel: Some(format_hex(self.panel)),
            raised: Some(format_hex(self.raised)),
            deep: Some(format_hex(self.deep)),
            border: Some(format_hex(self.border)),
            outline: Some(format_hex(self.outline)),
            text: Some(format_hex(self.text)),
            muted: Some(format_hex(self.muted)),
            dim: Some(format_hex(self.dim)),
            dimmer: Some(format_hex(self.dimmer)),
            accent: Some(format_hex(self.accent)),
            on_action: Some(format_hex(self.on_action)),
            danger: Some(format_hex(self.danger)),
            danger_pressed: Some(format_hex(self.danger_pressed)),
            on_danger: Some(format_hex(self.on_danger)),
            yellow: Some(format_hex(self.yellow)),
            red: Some(format_hex(self.red)),
            blue: Some(format_hex(self.blue)),
            green: Some(format_hex(self.green)),
        }
    }
}

/// Optional hex fields so TOML themes can override only a subset of tokens.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct PartialThemeColors {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bg: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub panel: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub raised: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub deep: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub border: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub outline: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub text: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub muted: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dim: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dimmer: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub accent: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub on_action: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub danger: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub danger_pressed: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub on_danger: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub yellow: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub red: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blue: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub green: Option<String>,
}

impl PartialThemeColors {
    fn iter_present(&self) -> impl Iterator<Item = (&'static str, &str)> {
        [
            ("bg", self.bg.as_deref()),
            ("panel", self.panel.as_deref()),
            ("raised", self.raised.as_deref()),
            ("deep", self.deep.as_deref()),
            ("border", self.border.as_deref()),
            ("outline", self.outline.as_deref()),
            ("text", self.text.as_deref()),
            ("muted", self.muted.as_deref()),
            ("dim", self.dim.as_deref()),
            ("dimmer", self.dimmer.as_deref()),
            ("accent", self.accent.as_deref()),
            ("on_action", self.on_action.as_deref()),
            ("danger", self.danger.as_deref()),
            ("danger_pressed", self.danger_pressed.as_deref()),
            ("on_danger", self.on_danger.as_deref()),
            ("yellow", self.yellow.as_deref()),
            ("red", self.red.as_deref()),
            ("blue", self.blue.as_deref()),
            ("green", self.green.as_deref()),
        ]
        .into_iter()
        .filter_map(|(k, v)| v.map(|s| (k, s)))
    }
}

impl Serialize for ThemeColors {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.to_partial().serialize(serializer)
    }
}
