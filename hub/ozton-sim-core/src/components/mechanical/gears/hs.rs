//! Original high-strength spur gears and steel pinion.
use crate::{MaterialKind, engineering::gear, spec::INCH_M};

pub const FACE_WIDTH_M: f64 = gear::HS_FACE_WIDTH_IN * INCH_M;
pub const SIZES: &[(&str, u16)] = &super::sizes(gear::HS_SIZES);

pub const fn material(teeth: u16) -> MaterialKind {
    match teeth {
        n if n as i64 == gear::HS_STEEL_TEETH => MaterialKind::STEEL,
        _ => MaterialKind::ACETAL_DELRIN,
    }
}
