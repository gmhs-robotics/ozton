//! Font selection and prerendered coverage masks adapted from RoboScope (634fb201d3b3).
//! See ROBOSCOPE-LICENSE-MIT. Ozton uses ab_glyph to rasterize the embedded Noto outlines.

use std::{
    collections::HashMap,
    sync::{Arc, LazyLock},
};

use ab_glyph::{Font, FontRef, ScaleFont};
use fast_image_resize::{
    FilterType, ImageViewMut, ResizeAlg, ResizeOptions, Resizer, images::TypedImageRef, pixels::U8,
};

const ASCII: std::ops::RangeInclusive<char> = ' '..='~';
const NOTO_MONO: &[u8] = include_bytes!("NotoMono-Regular.ttf");
const NOTO_SANS: &[u8] = include_bytes!("NotoSans-Regular.ttf");

static FONTS: LazyLock<HashMap<&'static str, Arc<PreRenderedFont>>> = LazyLock::new(|| {
    [
        ("NotoMono_49pt", 49.0, NOTO_MONO),
        ("NotoMono_39pt", 39.0, NOTO_MONO),
        ("NotoSans_54pt", 54.0, NOTO_SANS),
    ]
    .into_iter()
    .map(|(name, size, bytes)| (name, Arc::new(PreRenderedFont::new(bytes, size))))
    .collect()
});

pub(super) fn named(name: &str) -> Option<Arc<PreRenderedFont>> {
    let name = match name {
        "monospace" => "NotoMono_49pt",
        "proportional" => "NotoSans_54pt",
        name => name,
    };
    FONTS.get(name).cloned()
}

pub(super) struct PreRenderedFont {
    glyphs: Vec<RasterizedGlyph>,
    ascent: f32,
    height: f32,
}

impl PreRenderedFont {
    fn new(bytes: &'static [u8], pixels_per_em: f32) -> Self {
        let font = FontRef::try_from_slice(bytes).expect("bundled Noto font is valid");
        let units_per_em = font.units_per_em().expect("Noto font has units per em");
        let font = font.as_scaled(pixels_per_em * font.height_unscaled() / units_per_em);
        let glyphs = ASCII
            .map(|character| {
                let glyph = font.scaled_glyph(character);
                let mut result = RasterizedGlyph {
                    advance: font.h_advance(glyph.id),
                    ..RasterizedGlyph::default()
                };
                if let Some(outline) = font.outline_glyph(glyph) {
                    let bounds = outline.px_bounds();
                    result.left = bounds.min.x;
                    result.top = bounds.min.y;
                    result.width = bounds.width() as u32;
                    result.height = bounds.height() as u32;
                    result
                        .coverage
                        .resize((result.width * result.height) as usize, 0);
                    outline.draw(|x, y, alpha| {
                        // Match RoboScope's perceptual boost and four coverage levels.
                        let coverage = (alpha.sqrt() * 255.0) as u8 / 85 * 85;
                        result.coverage[(y * result.width + x) as usize] = coverage;
                    });
                }
                result
            })
            .collect();
        Self {
            glyphs,
            ascent: font.ascent(),
            height: font.height(),
        }
    }

    pub(super) fn ascent(&self, numerator: u32, denominator: u32) -> i32 {
        scale(self.ascent, numerator, denominator)
    }

    pub(super) fn height(&self, numerator: u32, denominator: u32) -> i32 {
        scale(self.height, numerator, denominator)
    }

    pub(super) fn glyph_for_char(&self, character: char) -> &RasterizedGlyph {
        let character = if ASCII.contains(&character) {
            character
        } else {
            '.'
        };
        &self.glyphs[usize::from(character as u8 - b' ')]
    }
}

fn scale(value: f32, numerator: u32, denominator: u32) -> i32 {
    (value * numerator as f32 / denominator as f32) as i32
}

#[derive(Default)]
pub(super) struct RasterizedGlyph {
    coverage: Vec<u8>,
    left: f32,
    top: f32,
    width: u32,
    height: u32,
    advance: f32,
}

impl RasterizedGlyph {
    pub(super) fn bounds(&self, numerator: u32, denominator: u32) -> [i32; 4] {
        [self.left, self.top, self.width as f32, self.height as f32]
            .map(|value| scale(value, numerator, denominator))
    }

    pub(super) fn advance(&self, numerator: u32, denominator: u32) -> i32 {
        scale(self.advance, numerator, denominator)
    }

    pub(super) fn render(
        &self,
        resizer: &mut Resizer,
        destination: &mut impl ImageViewMut<Pixel = U8>,
    ) {
        let source = TypedImageRef::<U8>::from_buffer(self.width, self.height, &self.coverage)
            .expect("glyph coverage matches its dimensions");
        let options = ResizeOptions::new().resize_alg(ResizeAlg::Convolution(FilterType::Bilinear));
        resizer
            .resize_typed(&source, destination, Some(&options))
            .expect("non-empty coverage images have matching pixel formats");
    }
}
