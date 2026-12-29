//! Isometric field transforms for mirroring autonomous routes across alliances and sides.

use core::f64::consts::{FRAC_PI_2, PI};

use ozton_math::{
    geometry::{DVec2, Pose, wrap_heading},
    qty,
    uom::si::f64::Angle,
};

/// Rigid field transformation used to mirror routes between alliances and starting sides.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Hash)]
pub enum FieldTransform {
    #[default]
    Identity,
    /// 180-degree rotation around field center: `(x, y) -> (-x, -y)`. Preserves chirality.
    Rotate180,
    /// Reflection across main diagonal `y = x`: `(x, y) -> (y, x)`. Flips chirality.
    ReflectDiagonal,
    /// Reflection across anti-diagonal `y = -x`: `(x, y) -> (-y, -x)`. Flips chirality.
    ReflectAntiDiagonal,
    /// Reflection across field Y axis: `(x, y) -> (-x, y)`. Flips chirality.
    FlipX,
    /// Reflection across field X axis: `(x, y) -> (x, -y)`. Flips chirality.
    FlipY,
}

impl FieldTransform {
    /// Whether this transform reverses handedness (clockwise vs counterclockwise turns).
    pub const fn flips_chirality(self) -> bool {
        matches!(
            self,
            Self::ReflectDiagonal | Self::ReflectAntiDiagonal | Self::FlipX | Self::FlipY
        )
    }

    /// Transform a 2D field position or displacement vector.
    pub const fn point(self, p: DVec2) -> DVec2 {
        match self {
            Self::Identity => p,
            Self::Rotate180 => DVec2::new(-p.x, -p.y),
            Self::ReflectDiagonal => DVec2::new(p.y, p.x),
            Self::ReflectAntiDiagonal => DVec2::new(-p.y, -p.x),
            Self::FlipX => DVec2::new(-p.x, p.y),
            Self::FlipY => DVec2::new(p.x, -p.y),
        }
    }

    /// Transform a field heading using Ozton's convention (`0` = +Y, `+` = CCW).
    pub fn heading(self, heading: Angle) -> Angle {
        let theta = heading.value;
        let out = match self {
            Self::Identity => theta,
            Self::Rotate180 => theta + PI,
            Self::ReflectDiagonal => -FRAC_PI_2 - theta,
            Self::ReflectAntiDiagonal => FRAC_PI_2 - theta,
            Self::FlipX => -theta,
            Self::FlipY => PI - theta,
        };
        wrap_heading(qty!((out) rad))
    }

    /// Transform a field pose `(position, heading)`.
    pub fn pose(self, pose: Pose) -> Pose {
        Pose::new(self.point(pose.position), self.heading(pose.heading))
    }

    /// Transform a signed angular sweep (negated under reflections).
    pub fn sweep(self, sweep: Angle) -> Angle {
        if self.flips_chirality() {
            -sweep
        } else {
            sweep
        }
    }

    /// Compose `self` after `first` (`self(first(p))`).
    pub const fn compose(self, first: Self) -> Self {
        use FieldTransform::*;
        match (self, first) {
            (Identity, x) | (x, Identity) => x,
            (Rotate180, Rotate180)
            | (ReflectDiagonal, ReflectDiagonal)
            | (ReflectAntiDiagonal, ReflectAntiDiagonal)
            | (FlipX, FlipX)
            | (FlipY, FlipY) => Identity,
            (Rotate180, ReflectDiagonal) | (ReflectDiagonal, Rotate180) => ReflectAntiDiagonal,
            (Rotate180, ReflectAntiDiagonal) | (ReflectAntiDiagonal, Rotate180) => ReflectDiagonal,
            (Rotate180, FlipX) | (FlipX, Rotate180) => FlipY,
            (Rotate180, FlipY) | (FlipY, Rotate180) => FlipX,
            (FlipX, FlipY)
            | (FlipY, FlipX)
            | (ReflectDiagonal, ReflectAntiDiagonal)
            | (ReflectAntiDiagonal, ReflectDiagonal) => Rotate180,
            _ => self,
        }
    }
}
