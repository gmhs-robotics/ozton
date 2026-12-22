//! VEX high-strength v2 spur gears. The 12T metal pinion is in the original HS family.
//! https://www.vexrobotics.com/gears.html
use crate::{MaterialKind, spec::INCH_M};

pub const FACE_WIDTH_M: f64 = 0.5 * INCH_M;
pub const SIZES: &[(&str, u16)] = &[
    ("276-7572", 24),
    ("276-7747", 36),
    ("276-7573", 48),
    ("276-7748", 60),
    ("276-7574", 72),
    ("276-7749", 84),
];

pub const fn material(teeth: u16) -> MaterialKind {
    match teeth {
        24 => MaterialKind::Steel,
        _ => MaterialKind::AcetalDelrin,
    }
}
