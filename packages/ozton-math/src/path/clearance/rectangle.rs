//! Departures and turning clearance inside a centered rectangular perimeter.

use glam::DVec2;
use uom::si::f64::{Angle, Length};

use super::{ConvexPolygon, Footprint, MAX_OBSTACLES, Obstacles, WallContact};
use crate::geometry::{Pose, direction};

#[derive(Clone, Copy, Debug)]
pub struct RectangularClearance {
    footprint: Footprint,
    usable: DVec2,
    margin: f64,
    obstacles: Obstacles,
}

impl RectangularClearance {
    pub fn new(footprint: Footprint, half_extents: DVec2, margin: Length) -> Option<Self> {
        let usable = half_extents - DVec2::splat(margin.value);
        (usable.is_finite() && usable.min_element() > 0.0 && margin.value >= 0.0).then_some(Self {
            footprint,
            usable,
            margin: margin.value,
            obstacles: [None; MAX_OBSTACLES],
        })
    }

    /// Re-express the physical chassis about a different body-frame reference.
    /// Walls and obstacles stay in the original world frame.
    pub fn with_reference_offset(mut self, offset: DVec2) -> Option<Self> {
        self.footprint = self.footprint.with_reference_offset(offset)?;
        Some(self)
    }

    /// Add a rectangle through the same convex geometry as all other obstacles.
    pub fn with_obstacle(self, min: DVec2, max: DVec2) -> Option<Self> {
        self.with_polygon(ConvexPolygon::rectangle(min, max)?)
    }

    pub fn with_polygon(mut self, polygon: ConvexPolygon) -> Option<Self> {
        *self.obstacles.iter_mut().find(|slot| slot.is_none())? = Some(polygon);
        Some(self)
    }

    fn obstacles_clear(&self, min: DVec2, max: DVec2) -> bool {
        self.obstacles
            .iter()
            .flatten()
            .all(|polygon| !polygon.intersects_aabb(min, max, self.margin))
    }

    fn sweep_clear(&self, pose: Pose, travel: DVec2) -> bool {
        let right = crate::geometry::rotation(pose.heading);
        let center = pose.position + right.rotate(self.footprint.center_offset);
        self.obstacles.iter().flatten().all(|polygon| {
            !polygon.intersects_sweep(
                center,
                right,
                self.footprint.half_extents,
                travel,
                self.margin,
            )
        })
    }

    /// Conservative swept AABB for constant-heading translation.
    pub fn contains_translation(&self, start: Pose, end: DVec2) -> bool {
        let (min, max) = self.footprint.bounds(start);
        let delta = end - start.position;
        self.wall_recovery_contains(min.min(min + delta), max.max(max + delta), min, max)
            && self.sweep_clear(start, delta)
    }

    /// Bound the rotation of every footprint corner over the heading interval.
    fn turn_bounds(&self, pose: Pose, yaw: [Angle; 2]) -> Option<(DVec2, DVec2)> {
        if !pose.is_finite()
            || !yaw.iter().all(|angle| angle.value.is_finite())
            || yaw[0].value > 0.0
            || yaw[1].value < 0.0
        {
            return None;
        }
        let half_span = ((yaw[1].value - yaw[0].value) * 0.5).min(core::f64::consts::PI);
        let center = (yaw[0].value + yaw[1].value) * 0.5;
        let (sin, cos) = libm::sincos(half_span);
        let orientation = crate::geometry::rotation(pose.heading + crate::qty!((center) rad));
        let half = self.footprint.half_extents;
        let corners = [
            DVec2::new(-half.x, -half.y),
            DVec2::new(-half.x, half.y),
            DVec2::new(half.x, -half.y),
            DVec2::new(half.x, half.y),
        ]
        .map(|corner| orientation.rotate(self.footprint.center_offset + corner));
        let support = |axis: DVec2| {
            corners
                .iter()
                .map(|&corner| rotated_support(corner, corner.length(), axis, sin, cos))
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let min = pose.position - DVec2::new(support(DVec2::NEG_X), support(DVec2::NEG_Y));
        let max = pose.position + DVec2::new(support(DVec2::X), support(DVec2::Y));
        Some((min, max))
    }

    /// Check the perimeter independently of fixed obstacles.
    pub fn wall_contains_aabb(&self, min: DVec2, max: DVec2) -> bool {
        min.is_finite()
            && max.is_finite()
            && min.cmple(max).all()
            && min.cmpge(-self.usable).all()
            && max.cmple(self.usable).all()
    }

    /// The physical perimeter, without the additional desired clearance.
    pub fn physical_wall_contains_aabb(&self, min: DVec2, max: DVec2) -> bool {
        let physical = self.usable + DVec2::splat(self.margin);
        let physical = physical * (1.0 + 8.0 * f64::EPSILON);
        min.is_finite()
            && max.is_finite()
            && min.cmple(max).all()
            && min.cmpge(-physical).all()
            && max.cmple(physical).all()
    }

    /// Check the explicitly surveyed contact against the actual footprint.
    /// Numerical roundoff is tolerated, not a physical starting gap.
    pub fn touches_wall(&self, pose: Pose, contact: WallContact) -> bool {
        let (min, max) = self.footprint.bounds(pose);
        let physical = self.usable + DVec2::splat(self.margin);
        let axis = contact.axis();
        let edge = if contact.inward()[axis] > 0.0 {
            min[axis]
        } else {
            -max[axis]
        };
        self.contains_physical_pose(pose)
            && (edge + physical[axis]).abs() <= 8.0 * f64::EPSILON * physical[axis]
    }

    /// Compare the swept envelope with its zero-command baseline on a
    /// surveyed contact wall. All other walls retain their physical bounds,
    /// and no new preferred-reserve deficit may be introduced on any wall.
    /// The caller must also check obstacles and inward corner motion.
    pub fn contact_recovery_contains(
        &self,
        contact: WallContact,
        min: DVec2,
        max: DVec2,
        baseline_min: DVec2,
        baseline_max: DVec2,
    ) -> bool {
        if !min.is_finite()
            || !max.is_finite()
            || !baseline_min.is_finite()
            || !baseline_max.is_finite()
            || !min.cmple(max).all()
            || !baseline_min.cmple(baseline_max).all()
        {
            return false;
        }
        let physical = self.usable + DVec2::splat(self.margin);
        let mut lower = -physical;
        let mut upper = physical;
        let axis = contact.axis();
        if contact.inward()[axis] > 0.0 {
            lower[axis] = lower[axis].min(baseline_min[axis]);
        } else {
            upper[axis] = upper[axis].max(baseline_max[axis]);
        }
        min.cmpge(lower.max((-self.usable).min(baseline_min))).all()
            && max.cmple(upper.min(self.usable.max(baseline_max))).all()
    }

    /// True when a measured body twist is consistent with non-outward motion
    /// at the surveyed wall within the supplied rate uncertainty. For command
    /// validation use zero uncertainty: every corner must move inward or tangent.
    pub fn contact_inward(
        &self,
        contact: WallContact,
        pose: Pose,
        rates: [f64; 3],
        uncertainty: [f64; 3],
    ) -> bool {
        if !pose.is_finite()
            || !rates.into_iter().all(f64::is_finite)
            || !uncertainty.into_iter().all(|v| v.is_finite() && v >= 0.0)
        {
            return false;
        }
        let [lateral, forward, yaw] = rates;
        let normal = contact.inward();
        let rotation = crate::geometry::rotation(pose.heading);
        let translation = rotation.rotate(DVec2::new(lateral, forward));
        let rate_error = normal.dot(rotation).abs() * uncertainty[0]
            + normal.dot(rotation.perp()).abs() * uncertainty[1];
        let half = self.footprint.half_extents;
        for x in [-half.x, half.x] {
            for y in [-half.y, half.y] {
                let offset = rotation.rotate(self.footprint.center_offset + DVec2::new(x, y));
                let arm = normal.dot(offset.perp());
                let velocity = normal.dot(translation) + arm * yaw;
                if velocity + rate_error + arm.abs() * uncertainty[2] < 0.0 {
                    return false;
                }
            }
        }
        true
    }

    /// Hard containment is unchanged. A sweep starting within the desired
    /// reserve may leave that reserve deficit unchanged or reduce it, but
    /// cannot increase it on any side or introduce a new deficit.
    pub fn wall_recovery_contains(
        &self,
        min: DVec2,
        max: DVec2,
        baseline_min: DVec2,
        baseline_max: DVec2,
    ) -> bool {
        self.physical_wall_contains_aabb(min, max)
            && self.physical_wall_contains_aabb(baseline_min, baseline_max)
            && min.cmpge((-self.usable).min(baseline_min)).all()
            && max.cmple(self.usable.max(baseline_max)).all()
    }

    /// Check the requested corner velocities against walls where the
    /// stopping envelope already consumes the desired clearance. This
    /// prevents a continuing outward command from exploiting momentum
    /// already present in the baseline envelope.
    pub fn wall_recovery_direction(
        &self,
        pose: Pose,
        forward: f64,
        yaw: f64,
        min: DVec2,
        max: DVec2,
    ) -> bool {
        if !pose.is_finite() || !forward.is_finite() || !yaw.is_finite() {
            return false;
        }
        let translation = direction(pose.heading) * forward;
        let half = self.footprint.half_extents;
        let rotation = crate::geometry::rotation(pose.heading);
        for x in [-half.x, half.x] {
            for y in [-half.y, half.y] {
                let offset = rotation.rotate(self.footprint.center_offset + DVec2::new(x, y));
                let velocity = translation + offset.perp() * yaw;
                for axis in 0..2 {
                    if (min[axis] < -self.usable[axis] && velocity[axis] < 0.0)
                        || (max[axis] > self.usable[axis] && velocity[axis] > 0.0)
                    {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// Check the uncertainty-expanded envelope against hard obstacles with
    /// the configured reserve. Virtual obstacles never receive wall recovery.
    pub fn obstacle_free_aabb(&self, min: DVec2, max: DVec2) -> bool {
        min.is_finite() && max.is_finite() && min.cmple(max).all() && self.obstacles_clear(min, max)
    }

    /// Physical wall containment with the normal obstacle clearance.
    pub fn contains_physical_pose(&self, pose: Pose) -> bool {
        if !pose.is_finite() {
            return false;
        }
        let (min, max) = self.footprint.bounds(pose);
        self.physical_wall_contains_aabb(min, max) && self.sweep_clear(pose, DVec2::ZERO)
    }

    /// Check the oriented footprint, not the full turning disk.
    pub fn contains_pose(&self, pose: Pose) -> bool {
        if !pose.is_finite() {
            return false;
        }
        let (min, max) = self.footprint.bounds(pose);
        self.wall_contains_aabb(min, max) && self.sweep_clear(pose, DVec2::ZERO)
    }

    /// Conservative bound for the swept footprint over interpolated poses.
    /// Every corner moves at most center travel plus radius times heading change.
    pub fn contains_segment(&self, a: Pose, b: Pose) -> bool {
        let travel = a.position.distance(b.position);
        let turn = crate::geometry::wrap_heading(b.heading - a.heading)
            .value
            .abs();
        // A fixed-heading translation has an exact swept footprint. In particular,
        // its first sample may legitimately touch a surveyed wall while departing.
        if turn == 0.0 {
            return self.contains_translation(a, b.position);
        }
        let pad = (travel + self.footprint.turn_radius() * turn) * 0.5;
        let (amin, amax) = self.footprint.bounds(a);
        let (bmin, bmax) = self.footprint.bounds(b);
        let min = amin.min(bmin) - DVec2::splat(pad);
        let max = amax.max(bmax) + DVec2::splat(pad);
        if !self.wall_contains_aabb(min, max) {
            return false;
        }
        if self.obstacles_clear(min, max) {
            return true;
        }
        // The enclosing AABB can falsely intersect a prop during a narrow
        // diagonal turn. Every intermediate footprint is within `pad` of
        // its nearer endpoint under linear position/shortest-yaw interpolation.
        // Certify both inflated oriented footprints instead of rejecting on AABB.
        [a, b].into_iter().all(|pose| {
            let right = crate::geometry::rotation(pose.heading);
            let center = pose.position + right.rotate(self.footprint.center_offset);
            self.obstacles.iter().flatten().all(|polygon| {
                !polygon.intersects_sweep(
                    center,
                    right,
                    self.footprint.half_extents,
                    DVec2::ZERO,
                    self.margin + pad,
                )
            })
        })
    }

    /// Check the actual shortest rotation, not the full turning disk.
    pub fn contains_turn(&self, pose: Pose, heading: Angle) -> bool {
        if !heading.value.is_finite() || !pose.is_finite() {
            return false;
        }
        let delta = crate::geometry::wrap_heading(heading - pose.heading);
        let zero = Angle::default();
        if delta.value.abs() < 1e-12 {
            return self.contains_physical_pose(pose);
        }
        self.turn_bounds(
            pose,
            if delta.value < 0.0 {
                [delta, zero]
            } else {
                [zero, delta]
            },
        )
        .is_some_and(|(min, max)| self.contains_aabb(min, max))
    }

    pub fn can_turn(&self, pose: Pose) -> bool {
        let radius = self.footprint.turn_radius() + self.margin;
        pose.is_finite()
            && pose.position.abs().cmple(self.turn_area(0.0)).all()
            && self
                .obstacles
                .iter()
                .flatten()
                .all(|polygon| !polygon.intersects_circle(pose.position, radius))
    }

    fn turn_area(&self, reserve: f64) -> DVec2 {
        self.usable - DVec2::splat(self.footprint.turn_radius() + reserve)
    }

    pub fn contains_aabb(&self, min: DVec2, max: DVec2) -> bool {
        min.is_finite() && max.is_finite() && min.cmple(max).all() && self.contains_bounds(min, max)
    }

    fn contains_bounds(&self, min: DVec2, max: DVec2) -> bool {
        min.cmpge(-self.usable).all()
            && max.cmple(self.usable).all()
            && self.obstacles_clear(min, max)
    }
}

/// Maximum projection of a vector rotated through any angle in [-yaw, yaw].
/// The maximum lies at the aligned direction or at one of the arc endpoints.
fn rotated_support(vector: DVec2, radius: f64, axis: DVec2, sin: f64, cos: f64) -> f64 {
    let dot = vector.dot(axis);
    if dot >= radius * cos {
        radius
    } else {
        dot * cos + vector.perp_dot(axis).abs() * sin
    }
}
