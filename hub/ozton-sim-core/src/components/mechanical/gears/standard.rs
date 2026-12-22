//! Standard VEX spur gear kit (276-2169).
use crate::spec::INCH_M;

pub const FACE_WIDTH_M: f64 = 0.25 * INCH_M;
pub const SIZES: &[(&str, u16)] = &[
    ("276-2169-001", 12),
    ("276-2169-002", 36),
    ("276-2169-003", 60),
    ("276-2169-004", 84),
];
