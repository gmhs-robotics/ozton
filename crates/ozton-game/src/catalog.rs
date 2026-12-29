// Reject any TOML key that would duplicate a CAD measurement.
#![deny(ambiguous_glob_reexports)]

#[allow(clippy::type_complexity)] // Compound rows are converted to named domain types.
mod specs {
    include!(concat!(env!("OUT_DIR"), "/engineering.rs"));
}

pub use specs::*;
pub mod stack;

// Both sources participate in the original public catalog paths.
pub mod field {
    mod measured {
        pub use crate::{
            catalog::stack::{
                CUP_DIVIDER_HALF_THICKNESS_M, CUP_HALF_LENGTH_M, CUP_RADIUS_M,
                CUP_RIM_INNER_RADIUS_M, CUP_WALL_INNER_RADIUS_M, CUP_WALL_OUTER_RADIUS_M,
                PIN_DIVIDER_RADIUS_M, PIN_HALF_LENGTH_M, PIN_HULLS, PIN_RADIUS_M,
            },
            portable::WALL_THICKNESS_M,
        };
        pub const CUP_WALL_SEGMENTS: i64 = crate::catalog::stack::CUP_WALL_SEGMENTS as i64;
    }
    pub use measured::*;

    pub use super::specs::field::*;
}

pub mod initial {
    mod measured {
        pub use crate::catalog::stack::{LYING_PIN_TILT_DEG, LYING_PIN_Z_M, NESTED_PIN_OFFSET_M};
    }
    pub use measured::*;

    pub use super::specs::initial::*;
}

pub mod perimeter {
    mod portable {
        pub use crate::portable::{
            HALF_SPAN_M as PORTABLE_HALF_SPAN_M, WALL_HEIGHT_M as PORTABLE_HEIGHT_M,
        };
    }
    pub use portable::*;

    pub use super::specs::perimeter::*;
}
