//! Swept-footprint checks for arcs and in-place turns of a rectangular robot.
mod polygon;
mod rectangle;
use core::f64::consts::TAU;

use glam::DVec2;
pub use polygon::{ConvexPolygon, MAX_OBSTACLES, MAX_POLYGON_VERTICES, Obstacles};
pub use rectangle::RectangularClearance;
use uom::si::f64::{Angle, Length};

use super::Path;
use crate::{
    geometry::{Pose, rotation},
    localization::range::Surface,
};

/// A surveyed physical wall. The caller must verify contact with the wall;
/// virtual exclusions and inferred near-wall poses are not contact observations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WallContact {
    Left,
    Right,
    Rear,
    Front,
}

impl WallContact {
    pub const fn axis(self) -> usize {
        match self {
            Self::Left | Self::Right => 0,
            Self::Rear | Self::Front => 1,
        }
    }

    /// Unit inward normal of the contacted wall.
    pub const fn inward(self) -> DVec2 {
        match self {
            Self::Left => DVec2::X,
            Self::Right => DVec2::NEG_X,
            Self::Rear => DVec2::Y,
            Self::Front => DVec2::NEG_Y,
        }
    }
}

/// The unilateral state constraint obtained from a verified flush placement
/// against a surveyed physical wall. Only the contacted plane is constrained;
/// virtual motion geometry is never included in this localization prior.
#[derive(Clone, Copy, Debug)]
pub struct WallContactConstraint {
    wall: WallContact,
    footprint: Footprint,
    plane: f64,
    tangential_sigma: Length,
}

impl WallContactConstraint {
    pub fn new(
        wall: WallContact,
        footprint: Footprint,
        half_extents: DVec2,
        pose: Pose,
        tangential_sigma: Length,
    ) -> Option<Self> {
        if !tangential_sigma.value.is_finite() || tangential_sigma.value < 0.0 {
            return None;
        }
        let field = RectangularClearance::new(footprint, half_extents, Length::default())?;
        let right = rotation(pose.heading);
        // A corner touching a wall is not evidence of flush alignment.
        if right.abs().min_element() > 8.0 * f64::EPSILON || !field.touches_wall(pose, wall) {
            return None;
        }
        Some(Self {
            wall,
            footprint,
            plane: -half_extents[wall.axis()],
            tangential_sigma,
        })
    }

    pub const fn wall(self) -> WallContact {
        self.wall
    }

    pub const fn tangential_sigma(self) -> Length {
        self.tangential_sigma
    }

    /// Orthogonal projection onto the physically feasible half-space at the
    /// measured heading. This conditions an estimate, never an actuator target.
    pub fn project(self, mut pose: Pose) -> Pose {
        let (min, max) = self.footprint.bounds(pose);
        let axis = self.wall.axis();
        let edge = if self.wall.inward()[axis] > 0.0 {
            min[axis]
        } else {
            -max[axis]
        };
        pose.position += self.wall.inward() * (self.plane - edge).max(0.0);
        pose
    }
}

/// A rectangular horizontal envelope measured from the center of rotation.
#[derive(Clone, Copy, Debug)]
pub struct Footprint {
    half_extents: DVec2,
    center_offset: DVec2,
}

impl Footprint {
    /// A footprint centered on the center of rotation, with width along X and length along Y.
    pub fn new(width: Length, height: Length) -> Option<Self> {
        Self::from_geometry_m([width.value, height.value], [0.; 2])
    }

    /// Chassis dimensions and center relative to the tracking origin, in metres.
    /// Shared by host planning and the firmware hardware description.
    pub fn from_geometry_m(size: [f64; 2], center: [f64; 2]) -> Option<Self> {
        let size = DVec2::from_array(size);
        let center_offset = DVec2::from_array(center);
        (size.is_finite() && size.min_element() > 0.0 && center_offset.is_finite()).then_some(
            Self {
                half_extents: size * 0.5,
                center_offset,
            },
        )
    }

    /// Distances from the center of rotation to the left, right, rear, and front edges.
    pub fn from_extents(left: Length, right: Length, rear: Length, front: Length) -> Option<Self> {
        let negative = DVec2::new(left.value, rear.value);
        let positive = DVec2::new(right.value, front.value);
        if !negative.is_finite()
            || !positive.is_finite()
            || negative.min_element() < 0.0
            || positive.min_element() < 0.0
        {
            return None;
        }
        let mut footprint = Self::new(left + right, rear + front)?;
        footprint.center_offset = (positive - negative) * 0.5;
        Some(footprint)
    }

    /// Express the same physical envelope relative to a different body-frame
    /// reference point, without changing its dimensions or world geometry.
    pub fn with_reference_offset(mut self, offset: DVec2) -> Option<Self> {
        if !offset.is_finite() {
            return None;
        }
        self.center_offset -= offset;
        self.center_offset.is_finite().then_some(self)
    }

    /// Field-aligned minimum and maximum corners in metres at the tracked pose.
    pub fn bounds(self, pose: Pose) -> (DVec2, DVec2) {
        let rotation = rotation(pose.heading);
        let center = pose.position + rotation.rotate(self.center_offset);
        let extent =
            rotation.abs() * self.half_extents.x + rotation.perp().abs() * self.half_extents.y;
        (center - extent, center + extent)
    }

    fn turn_radius(self) -> f64 {
        (self.half_extents + self.center_offset.abs()).length()
    }

    /// Check the disk swept by the corners over a full turn.
    pub fn can_turn(self, pose: Pose, walls: &[Surface], clearance: Length) -> bool {
        let radius = self.turn_radius() + clearance.value;
        pose.is_finite()
            && clearance.value.is_finite()
            && clearance.value >= 0.0
            && walls.iter().all(|wall| {
                let edge = wall.end - wall.start;
                let along = ((pose.position - wall.start).dot(edge) / edge.length_squared())
                    .clamp(0.0, 1.0);
                pose.position.distance_squared(wall.start + edge * along) > radius * radius
            })
    }

    /// Exact bounds of every corner over a constant-radius forward arc.
    /// The signed sweep follows the field convention, with positive angles turning left.
    pub fn forward_arc_bounds(
        self,
        start: Pose,
        radius: Length,
        sweep: Angle,
    ) -> Option<(DVec2, DVec2)> {
        if !start.is_finite()
            || !radius.value.is_finite()
            || radius.value <= 0.0
            || !sweep.value.is_finite()
            || sweep.value.abs() > TAU
        {
            return None;
        }
        let pivot = arc_pivot(start, radius, sweep);
        let end_rotation = rotation(sweep);
        let mut min = DVec2::splat(f64::INFINITY);
        let mut max = DVec2::splat(f64::NEG_INFINITY);
        let mut include = |point: DVec2| {
            min = min.min(point);
            max = max.max(point);
        };
        for x in [-self.half_extents.x, self.half_extents.x] {
            for y in [-self.half_extents.y, self.half_extents.y] {
                let corner = start.transform_point(self.center_offset + DVec2::new(x, y));
                let spoke = corner - pivot;
                include(corner);
                include(pivot + end_rotation.rotate(spoke));
                for axis in [DVec2::X, DVec2::Y, DVec2::NEG_X, DVec2::NEG_Y] {
                    let angle = libm::atan2(spoke.perp_dot(axis), spoke.dot(axis));
                    let directed = (angle * sweep.value.signum() + TAU) % TAU;
                    if directed <= sweep.value.abs() {
                        include(pivot + axis * spoke.length());
                    }
                }
            }
        }
        Some((min, max))
    }
}

/// The center-of-rotation pose after a forward arc of the given radius and sweep.
pub fn forward_arc_end(start: Pose, radius: Length, sweep: Angle) -> Pose {
    let pivot = arc_pivot(start, radius, sweep);
    Pose {
        position: pivot + rotation(sweep).rotate(start.position - pivot),
        heading: start.heading + sweep,
    }
}

fn arc_pivot(start: Pose, radius: Length, sweep: Angle) -> DVec2 {
    start.transform_point(DVec2::new(-sweep.value.signum() * radius.value, 0.0))
}

/// Validate the oriented footprint over each interpolated segment, including reverse travel.
pub fn clear_path(path: &Path, reverse: bool, field: RectangularClearance) -> bool {
    let facing = crate::qty!((if reverse { core::f64::consts::PI } else { 0.0 }) rad);
    let pose =
        |sample: &super::PathSample| Pose::new(sample.pose.position, sample.pose.heading + facing);
    path.samples()
        .windows(2)
        .all(|pair| field.contains_segment(pose(&pair[0]), pose(&pair[1])))
}

/// Check the swept footprint cooperatively, with a cancellation checkpoint
/// between segments. The synchronous variant remains available to host tools.
pub async fn clear_path_cooperative<F>(
    path: &Path,
    reverse: bool,
    field: RectangularClearance,
    mut checkpoint: F,
) -> bool
where
    F: core::ops::AsyncFnMut() -> bool,
{
    let facing = crate::qty!((if reverse { core::f64::consts::PI } else { 0.0 }) rad);
    let pose =
        |sample: &super::PathSample| Pose::new(sample.pose.position, sample.pose.heading + facing);
    for pair in path.samples().windows(2) {
        if !checkpoint().await || !field.contains_segment(pose(&pair[0]), pose(&pair[1])) {
            return false;
        }
    }
    true
}
