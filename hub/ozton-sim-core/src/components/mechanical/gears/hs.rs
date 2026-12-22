//! Original high-strength spur gears and steel pinion.
use crate::{MaterialKind, spec::INCH_M};

pub const FACE_WIDTH_M: f64 = 0.5 * INCH_M;
pub const SIZES: &[(&str, u16)] = &[
    ("276-2251", 12),
    ("276-5034", 36),
    ("276-5035", 60),
    ("276-3438", 84),
];

pub const fn material(teeth: u16) -> MaterialKind {
    match teeth {
        12 => MaterialKind::Steel,
        _ => MaterialKind::AcetalDelrin,
    }
}
