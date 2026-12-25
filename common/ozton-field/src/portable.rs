//! Nominal VEX Portable Competition Field perimeter.

use ozton_math::{qty, uom::si::f64::Length};

include!(concat!(env!("OUT_DIR"), "/portable.rs"));

pub const HALF_SPAN: Length = qty!((HALF_SPAN_M) m);
pub const WIDTH: Length = qty!((2.0 * HALF_SPAN.value) m);
pub const LENGTH: Length = WIDTH;
pub const WALL_HEIGHT: Length = qty!((WALL_HEIGHT_M) m);
pub const WALL_THICKNESS: Length = qty!((WALL_THICKNESS_M) m);
