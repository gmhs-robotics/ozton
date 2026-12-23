//! Standard VEX spur gear kit (276-2169).
use crate::{engineering::gear, spec::INCH_M};

pub const FACE_WIDTH_M: f64 = gear::STANDARD_FACE_WIDTH_IN * INCH_M;
pub const SIZES: &[(&str, u16)] = &super::sizes(gear::STANDARD_SIZES);
