//! Composite RoboScope's scaled glyph masks into the Ozton LCD canvas.

use std::sync::Arc;

use fast_image_resize::{images::TypedImage, pixels::U8};
use ozton_sim_core::protocol::rgb565_to_rgba8;

use super::{
    DisplayState, H, W,
    font::{self, PreRenderedFont},
    rgb888_to_rgb565,
};

#[derive(Clone)]
pub(super) struct TextStyle {
    font: Arc<PreRenderedFont>,
    scale: (u32, u32),
}

impl Default for TextStyle {
    fn default() -> Self {
        Self::named("monospace", (1, 3))
    }
}

impl TextStyle {
    pub(super) fn named(name: &str, scale: (u32, u32)) -> Self {
        Self {
            font: font::named(name).expect("built-in simulator font"),
            scale,
        }
    }

    pub(super) fn select_font(&mut self, name: &str) {
        if let Some(font) = font::named(name) {
            self.font = font;
        }
    }

    pub(super) fn set_scale(&mut self, numerator: u32, denominator: u32) {
        let denominator = denominator.max(1);
        self.scale = (
            numerator.max(1).min(denominator.saturating_mul(4)),
            denominator,
        );
    }

    pub(super) fn line_height(&self) -> i32 {
        let (num, den) = self.scale;
        self.font.height(num, den).max(1)
    }

    pub(super) fn width(&self, text: &str) -> i32 {
        let (num, den) = self.scale;
        text.lines()
            .map(|line| {
                line.chars()
                    .map(|ch| self.font.glyph_for_char(ch).advance(num, den))
                    .sum()
            })
            .max()
            .unwrap_or(0)
    }

    pub(super) fn height(&self, text: &str) -> i32 {
        let lines = i32::try_from(text.lines().count().max(1)).unwrap_or(i32::MAX);
        (self.line_height() + 2)
            .saturating_mul(lines)
            .saturating_sub(2)
    }
}

impl DisplayState {
    pub(super) fn draw_text(&mut self, x: i32, y: i32, opaque: bool, text: &str) {
        self.draw_styled_text(x, y, opaque, text, &self.text_style.clone());
    }

    pub(super) fn draw_styled_text(
        &mut self,
        x: i32,
        y: i32,
        opaque: bool,
        text: &str,
        style: &TextStyle,
    ) {
        let (num, den) = style.scale;
        let ascent = style.font.ascent(num, den);
        let height = style.line_height();
        let foreground = self.fg_rgb.to_be_bytes();
        let mut top = y;

        for line in text.lines() {
            if top > self.clip[3] {
                break;
            }
            let width = style.width(line);
            if opaque && width > 0 {
                self.fill_rect(
                    x,
                    top,
                    x.saturating_add(width - 1),
                    top.saturating_add(height - 1),
                    self.bg_rgb,
                );
            }

            let mut cursor = x;
            for character in line.chars() {
                let glyph = style.font.glyph_for_char(character);
                let [offset_x, offset_y, width, height] = glyph.bounds(num, den);
                let left = cursor.saturating_add(offset_x);
                let glyph_top = top.saturating_add(ascent + offset_y);
                self.blend_glyph(glyph, [left, glyph_top, width, height], foreground);
                cursor = cursor.saturating_add(glyph.advance(num, den));
                if cursor > self.clip[2] {
                    break;
                }
            }
            top = top.saturating_add(height + 2);
        }
        self.commit_immediate();
    }

    fn blend_glyph(
        &mut self,
        glyph: &super::font::RasterizedGlyph,
        [left, top, width, height]: [i32; 4],
        [_, red, green, blue]: [u8; 4],
    ) {
        let first_x = left.max(self.clip[0]).max(0);
        let first_y = top.max(self.clip[1]).max(0);
        let end_x = left
            .saturating_add(width)
            .min(self.clip[2] + 1)
            .min(W as i32);
        let end_y = top
            .saturating_add(height)
            .min(self.clip[3] + 1)
            .min(H as i32);
        if first_x >= end_x || first_y >= end_y {
            return;
        }
        self.glyph_mask.resize((width * height) as usize, 0);
        let mut mask =
            TypedImage::<U8>::from_buffer(width as u32, height as u32, &mut self.glyph_mask)
                .expect("glyph mask matches the scaled dimensions");
        glyph.render(&mut self.glyph_resizer, &mut mask);
        for y in first_y..end_y {
            for x in first_x..end_x {
                let alpha = u32::from(self.glyph_mask[((y - top) * width + (x - left)) as usize]);
                if alpha == 0 {
                    continue;
                }
                let pixel = &mut self.back[y as usize * W + x as usize];
                let [r, g, b, _] = rgb565_to_rgba8(*pixel);
                let blend = |fg: u8, bg: u8| {
                    ((u32::from(fg) * alpha + u32::from(bg) * (255 - alpha)) / 255) as u8
                };
                *pixel = rgb888_to_rgb565(u32::from_be_bytes([
                    0,
                    blend(red, r),
                    blend(green, g),
                    blend(blue, b),
                ]));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proportional_text_measures_and_renders_with_coverage() {
        let mut display = DisplayState::new();
        display.text_style.select_font("proportional");
        assert!(display.text_style.width("WWW") > display.text_style.width("iii"));
        display.draw_text(-3, 2, true, "Wing\nwide");
        assert!(
            display
                .back
                .iter()
                .any(|&pixel| pixel != 0 && pixel != u16::MAX)
        );
        assert_eq!(display.text_style.width("é"), display.text_style.width("."));
    }
}
