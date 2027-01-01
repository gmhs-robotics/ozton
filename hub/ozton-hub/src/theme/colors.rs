//! Serializable theme colors, hex conversion and palette generation.
use std::{collections::BTreeMap, sync::LazyLock};

use enum_map::EnumMap;
use gpui::{rgb, Rgba};
use serde::{Deserialize, Serialize};
use strum::{EnumMessage, VariantArray};

use super::Palette;

/// Parses `#RRGGBB`, `RRGGBB`, or `#RGB` into a packed `0xRRGGBB` value.
pub fn parse_hex(input: &str) -> Result<u32, crate::HubError> {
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
        6 => Ok(u32::from_str_radix(raw, 16).map_err(|_| format!("invalid hex color '{input}'"))?),
        _ => Err(format!("expected #RRGGBB hex color, got '{input}'").into()),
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

/// Semantic roles shared by the TOML loader, editor, and GPUI palette.
#[derive(
    Clone,
    Copy,
    Debug,
    PartialEq,
    Eq,
    Hash,
    PartialOrd,
    Ord,
    enum_map::Enum,
    strum::VariantArray,
    strum::EnumMessage,
    Deserialize,
    Serialize,
)]
#[serde(rename_all = "snake_case")]
pub enum ColorKey {
    #[strum(message = "Window background")]
    Bg,
    #[strum(message = "Panel & sidebar")]
    Panel,
    #[strum(message = "Raised control")]
    Raised,
    #[strum(message = "Viewport canvas")]
    Deep,
    #[strum(message = "Border hairline")]
    Border,
    #[strum(message = "Control outline")]
    Outline,
    #[strum(message = "Primary text")]
    Text,
    #[strum(message = "Secondary label")]
    Muted,
    #[strum(message = "Dim hint text")]
    Dim,
    #[strum(message = "Decorative text")]
    Dimmer,
    #[strum(message = "Accent")]
    Accent,
    #[strum(message = "Text on accent")]
    OnAction,
    #[strum(message = "Danger")]
    Danger,
    #[strum(message = "Danger pressed")]
    DangerPressed,
    #[strum(message = "Text on danger")]
    OnDanger,
    #[strum(message = "Yellow")]
    Yellow,
    #[strum(message = "Red")]
    Red,
    #[strum(message = "Blue")]
    Blue,
    #[strum(message = "Green")]
    Green,
    #[strum(message = "Pad A")]
    PadA,
    #[strum(message = "Pad B / Circle")]
    PadB,
    #[strum(message = "Pad X / Cross")]
    PadX,
    #[strum(message = "Pad Y")]
    PadY,
    #[strum(message = "Pad Square")]
    PadSquare,
    #[strum(message = "Pad Triangle")]
    PadTriangle,
}

pub type PartialThemeColors = BTreeMap<ColorKey, String>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThemeColors(EnumMap<ColorKey, u32>);

impl ThemeColors {
    pub fn fields() -> impl Iterator<Item = (ColorKey, &'static str)> {
        ColorKey::VARIANTS
            .iter()
            .copied()
            .map(|key| (key, key.get_message().expect("color role has a label")))
    }

    pub fn fallback(is_light: bool) -> Self {
        #[derive(Deserialize)]
        struct Defaults {
            light: PartialThemeColors,
            dark: PartialThemeColors,
        }
        static BASE: LazyLock<(ThemeColors, ThemeColors)> = LazyLock::new(|| {
            let defaults: Defaults = toml::from_str(include_str!("../../themes/ozton.toml"))
                .expect("bundled Ozton theme must parse");
            let complete = |colors: PartialThemeColors| {
                ThemeColors(EnumMap::from_fn(|key| {
                    parse_hex(&colors[&key]).expect("invalid bundled color")
                }))
            };
            (complete(defaults.light), complete(defaults.dark))
        });
        if is_light {
            BASE.0
        } else {
            BASE.1
        }
    }

    pub fn get(&self, key: ColorKey) -> u32 {
        self.0[key]
    }
    pub fn set(&mut self, key: ColorKey, value: u32) {
        self.0[key] = value;
    }

    pub fn to_palette(self, is_light: bool) -> Palette {
        Palette {
            is_light,
            bg: rgb(self.get(ColorKey::Bg)),
            panel: rgb(self.get(ColorKey::Panel)),
            raised: rgb(self.get(ColorKey::Raised)),
            border: rgb(self.get(ColorKey::Border)),
            text: rgb(self.get(ColorKey::Text)),
            dim: rgb(self.get(ColorKey::Dim)),
            dimmer: rgb(self.get(ColorKey::Dimmer)),
            accent: rgb(self.get(ColorKey::Accent)),
            yellow: rgb(self.get(ColorKey::Yellow)),
            red: rgb(self.get(ColorKey::Red)),
            blue: rgb(self.get(ColorKey::Blue)),
            green: rgb(self.get(ColorKey::Green)),
            pad_a: rgb(self.get(ColorKey::PadA)),
            pad_b: rgb(self.get(ColorKey::PadB)),
            pad_x: rgb(self.get(ColorKey::PadX)),
            pad_y: rgb(self.get(ColorKey::PadY)),
            pad_square: rgb(self.get(ColorKey::PadSquare)),
            pad_triangle: rgb(self.get(ColorKey::PadTriangle)),
            deep: rgb(self.get(ColorKey::Deep)),
            on_action: rgb(self.get(ColorKey::OnAction)),
            muted: rgb(self.get(ColorKey::Muted)),
            outline: rgb(self.get(ColorKey::Outline)),
            danger: rgb(self.get(ColorKey::Danger)),
            danger_pressed: rgb(self.get(ColorKey::DangerPressed)),
            on_danger: rgb(self.get(ColorKey::OnDanger)),
        }
    }

    /// Two-stop swatch gradient for theme preview orbs.
    pub fn swatch_stops(self, is_light: bool) -> (Rgba, Rgba) {
        if is_light {
            (
                rgb(mix_rgb(self.get(ColorKey::Accent), 0xFFFFFF, 0.25)),
                rgb(mix_rgb(
                    self.get(ColorKey::Panel),
                    self.get(ColorKey::Deep),
                    0.35,
                )),
            )
        } else {
            (
                rgb(mix_rgb(
                    self.get(ColorKey::Accent),
                    self.get(ColorKey::Text),
                    0.15,
                )),
                rgb(mix_rgb(
                    self.get(ColorKey::Deep),
                    self.get(ColorKey::Bg),
                    0.5,
                )),
            )
        }
    }

    pub fn merge_partial(mut self, partial: &PartialThemeColors) -> Result<Self, crate::HubError> {
        for (&key, value) in partial {
            self.set(key, parse_hex(value)?);
        }
        Ok(self)
    }

    pub fn to_partial(self) -> PartialThemeColors {
        self.0
            .into_iter()
            .map(|(key, value)| (key, format_hex(value)))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pad_colors_inherit_and_round_trip_independently_of_status_colors() {
        let legacy = toml::from_str("green = '#115511'").unwrap();
        let custom = toml::from_str("pad_a = '#F0C'\npad_triangle = '#00FFBB'").unwrap();
        for light in [false, true] {
            let base = ThemeColors::fallback(light);
            let inherited = base.merge_partial(&legacy).unwrap();
            assert_eq!(inherited.get(ColorKey::PadA), base.get(ColorKey::PadA));
            let changed = inherited.merge_partial(&custom).unwrap();
            let encoded = toml::to_string(&changed.to_partial()).unwrap();
            let decoded = base
                .merge_partial(&toml::from_str(&encoded).unwrap())
                .unwrap();
            assert_eq!(decoded, changed);
            let p = decoded.to_palette(light);
            assert_eq!(p.green, rgb(0x115511));
            assert_eq!(p.pad_a, rgb(0xFF00CC));
            assert_eq!(p.pad_triangle, rgb(0x00FFBB));
        }
    }
}
