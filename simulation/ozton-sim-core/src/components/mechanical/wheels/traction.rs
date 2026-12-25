//! A continuous tread resists lateral movement directly at the contact patch.
use super::WheelSize;
use crate::{WheelSurfaceKind::Traction, engineering::wheel};

pub const SIZES: &[WheelSize] = &WheelSize::table(Traction, wheel::TRACTION_SIZES);
