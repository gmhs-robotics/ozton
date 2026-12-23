//! VEX high-strength v2 spur gears. The 12T metal pinion is in the original HS family.
//! https://www.vexrobotics.com/gears.html
use crate::{MaterialKind, engineering::gear, spec::INCH_M};

pub const FACE_WIDTH_M: f64 = gear::HS_V2_FACE_WIDTH_IN * INCH_M;
pub const SIZES: &[(&str, u16)] = &super::sizes(gear::HS_V2_SIZES);

pub const fn material(teeth: u16) -> MaterialKind {
    match teeth {
        n if n as i64 == gear::HS_V2_STEEL_TEETH => MaterialKind::STEEL,
        _ => MaterialKind::ACETAL_DELRIN,
    }
}
