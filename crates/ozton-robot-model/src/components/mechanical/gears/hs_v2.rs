//! VEX high-strength v2 spur gears. The 12T metal pinion is in the original HS family.
//! https://www.vexrobotics.com/gears.html
use crate::{
    MaterialKind,
    engineering::{gear, gears},
    spec::INCH_M,
};

pub const FACE_WIDTH_M: f64 = gear::HS_V2_FACE_WIDTH_IN * INCH_M;
pub const SIZES: &[(&str, u16)] = &super::sizes::<{ gears::HS_V2.len() }>(gears::HS_V2);

pub const fn material(teeth: u16) -> MaterialKind {
    super::material(gears::HS_V2, teeth)
}
