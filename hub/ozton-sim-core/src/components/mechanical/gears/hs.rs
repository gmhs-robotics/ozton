//! Original high-strength spur gears and steel pinion.
use crate::{
    MaterialKind,
    engineering::{gear, gears},
    spec::INCH_M,
};

pub const FACE_WIDTH_M: f64 = gear::HS_FACE_WIDTH_IN * INCH_M;
pub const SIZES: &[(&str, u16)] = &super::sizes::<{ gears::HS.len() }>(gears::HS);

pub const fn material(teeth: u16) -> MaterialKind {
    super::material(gears::HS, teeth)
}
