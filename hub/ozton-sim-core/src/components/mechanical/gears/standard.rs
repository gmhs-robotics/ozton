//! Standard VEX spur gear kit (276-2169).
use crate::{
    MaterialKind,
    engineering::{gear, gears},
    spec::INCH_M,
};

pub const FACE_WIDTH_M: f64 = gear::STANDARD_FACE_WIDTH_IN * INCH_M;
pub const SIZES: &[(&str, u16)] = &super::sizes::<{ gears::STANDARD.len() }>(gears::STANDARD);

pub const fn material(teeth: u16) -> MaterialKind {
    super::material(gears::STANDARD, teeth)
}
