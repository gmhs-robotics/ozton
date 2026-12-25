//! Unified VEX field models, perimeter geometry, game elements, and route mirroring.
#![cfg_attr(not(feature = "simulation"), no_std)]

#[cfg(feature = "simulation")]
pub mod simulation;

extern crate alloc;

#[cfg(feature = "override")]
pub use games::override_game;

/// Compile-time field dimensions and rules shared by firmware and Hub.
pub mod catalog;
pub mod games;
pub use games::{Game, Referee};
mod perimeter;
pub mod portable;
mod transform;

pub use ozton_math::localization::surface::{MotionMap, Surface, SurfaceMap};
pub use perimeter::{Boundary, Field, FieldBoundary, Perimeter, Setup, Wall, pose_from_wall};
pub use transform::FieldTransform;

/// The team's competition alliance.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Hash)]
#[cfg_attr(
    feature = "simulation",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum Alliance {
    Red,
    #[default]
    Blue,
}

impl Alliance {
    /// The opposing alliance.
    pub const fn opposite(self) -> Self {
        match self {
            Self::Red => Self::Blue,
            Self::Blue => Self::Red,
        }
    }

    /// Alias for `opposite` for compatibility.
    pub const fn opponent(self) -> Self {
        self.opposite()
    }
}

/// Autonomous starting side relative to the alliance's field corner.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Hash)]
pub enum Side {
    Left,
    #[default]
    Right,
}

impl Side {
    /// The opposite side on the same alliance.
    pub const fn opposite(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Left,
        }
    }
}
