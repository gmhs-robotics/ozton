//! Nominal VEX Portable Competition Field perimeter.

use ozton_math::{qty, uom::si::f64::Length};

use crate::catalog::perimeter;

pub const HALF_SPAN: Length = qty!((perimeter::PORTABLE_HALF_SPAN_M) m);
pub const WIDTH: Length = qty!((2.0 * HALF_SPAN.value) m);
pub const LENGTH: Length = WIDTH;
pub const WALL_HEIGHT: Length = qty!((perimeter::PORTABLE_HEIGHT_IN) in);
