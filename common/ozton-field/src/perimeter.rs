//! Physical VEX field perimeters, setup modes, and wall-referenced start pose helpers.

use ozton_math::{
    geometry::{DVec2, Pose},
    path::clearance::Footprint,
    qty,
    uom::si::f64::{Angle, Length},
};

use crate::{MotionMap, SurfaceMap, catalog::perimeter};

/// Competition setup mode (determines field scoring piece placements).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Hash)]
pub enum Setup {
    #[default]
    Match,
    Skills,
}

/// Cardinal perimeter wall in centered field coordinates (`+X` east, `+Y` north).
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum Wall {
    North,
    South,
    East,
    West,
}

/// Physical perimeter dimensions for a VEX field.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Perimeter {
    #[default]
    Portable,
    Metal,
    Custom {
        width: Length,
        length: Length,
        height: Length,
    },
}

impl Perimeter {
    pub fn dimensions(self) -> (Length, Length, Length) {
        match self {
            Self::Portable => (
                crate::portable::WIDTH,
                crate::portable::LENGTH,
                crate::portable::WALL_HEIGHT,
            ),
            Self::Metal => (
                qty!((perimeter::METAL_WIDTH_IN) in),
                qty!((perimeter::METAL_WIDTH_IN) in),
                qty!((perimeter::METAL_HEIGHT_IN) in),
            ),
            Self::Custom {
                width,
                length,
                height,
            } => (width, length, height),
        }
    }

    pub fn contact_bounds(self) -> Option<FieldBoundary> {
        let (width, length, height) = self.dimensions();
        if ![width, length, height]
            .iter()
            .all(|d| d.value.is_finite() && d.value > 0.0)
        {
            return None;
        }
        FieldBoundary::new(DVec2::new(width.value, length.value) * 0.5)
    }

    pub fn surface_map(self) -> Option<SurfaceMap> {
        let (_, _, height) = self.dimensions();
        let half = self.contact_bounds()?.half_extents();
        let mut map = SurfaceMap::new();
        map.add_perimeter(-half, half, height).then_some(map)
    }
}

/// Surveyed physical walls for optional corner and flush-contact pose registration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldBoundary(DVec2);

impl FieldBoundary {
    pub const UNIT: Self = Self(DVec2::ONE);

    pub fn new(half_extents: DVec2) -> Option<Self> {
        (half_extents.is_finite() && half_extents.min_element() > 0.0).then_some(Self(half_extents))
    }

    pub const fn half_extents(self) -> DVec2 {
        self.0
    }
}

/// Optional physical registration bounds carried by an estimator.
pub trait Boundary: Copy {
    fn bounds(self) -> Option<DVec2>;
}

impl Boundary for () {
    fn bounds(self) -> Option<DVec2> {
        None
    }
}

impl Boundary for FieldBoundary {
    fn bounds(self) -> Option<DVec2> {
        Some(self.0)
    }
}

/// Unified interface implemented by game field descriptions (e.g. `OverrideField`).
pub trait Field {
    fn perimeter(&self) -> Perimeter;
    fn setup(&self) -> Setup;
    fn contact_bounds(&self) -> Option<FieldBoundary> {
        self.perimeter().contact_bounds()
    }
    fn surface_map(&self) -> Option<SurfaceMap>;
    fn motion_map(&self) -> Option<MotionMap>;
}

/// Compute a robot start pose referenced from a cardinal perimeter wall and an
/// inward distance from the perpendicular North/East (or South/West) wall.
///
/// - `wall`: the wall behind or alongside which `wall_gap` is measured along the wall normal.
/// - `wall_gap`: clearance between the chassis outer bounding box and `wall`.
/// - `cross_gap`: clearance from the positive perpendicular edge (`+Y` for East/West, `+X` for North/South).
pub fn pose_from_wall(
    bounds: FieldBoundary,
    wall: Wall,
    wall_gap: Length,
    cross_gap: Length,
    heading: Angle,
    footprint: Footprint,
) -> Option<Pose> {
    if !wall_gap.value.is_finite() || !cross_gap.value.is_finite() || !heading.value.is_finite() {
        return None;
    }
    let half = bounds.half_extents();
    let (min, max) = footprint.bounds(Pose::new(DVec2::ZERO, heading));
    let position = match wall {
        Wall::East => DVec2::new(
            half.x - max.x - wall_gap.value,
            half.y - max.y - cross_gap.value,
        ),
        Wall::West => DVec2::new(
            -half.x - min.x + wall_gap.value,
            half.y - max.y - cross_gap.value,
        ),
        Wall::North => DVec2::new(
            half.x - max.x - cross_gap.value,
            half.y - max.y - wall_gap.value,
        ),
        Wall::South => DVec2::new(
            half.x - max.x - cross_gap.value,
            -half.y - min.y + wall_gap.value,
        ),
    };
    Some(Pose::new(position, heading))
}
