//! Field and robot geometry in meters and radians.

use core::f64::consts::{PI, TAU};

pub use glam::DVec2;
use uom::si::{
    f64::{Angle, AngularVelocity, Length, Velocity},
    velocity::meter_per_second,
};

/// Counterclockwise heading from +Y forward, wrapped to [-π, π).
pub fn wrap_heading(angle: Angle) -> Angle {
    let radians = angle.value;
    if (-PI..PI).contains(&radians) {
        return angle;
    }
    // A wrapped heading plus a normal control increment rarely spans
    // more than one turn. Avoid a general floating remainder in that case.
    if (PI..PI + TAU).contains(&radians) {
        return crate::qty!((radians - TAU) rad);
    }
    if (-PI - TAU..-PI).contains(&radians) {
        return crate::qty!((radians + TAU) rad);
    }
    let wrapped = (radians + PI) % TAU;
    crate::qty!((if wrapped < 0.0 {
            wrapped + PI
        } else {
            wrapped - PI
        }) rad)
}

/// Converts clockwise compass degrees from field +Y to a mathematical heading.
pub fn compass_heading(clockwise: Angle) -> Angle {
    wrap_heading(-clockwise)
}

/// Forward unit vector at a heading: 0 faces +Y, +π/2 faces -X (left).
pub fn direction(heading: Angle) -> DVec2 {
    let (sin, cos) = libm::sincos(heading.value);
    DVec2::new(-sin, cos)
}

/// Heading toward a right/forward displacement. Zero displacement yields zero.
pub fn bearing(displacement: DVec2) -> Angle {
    crate::qty!((libm::atan2(-displacement.x, displacement.y)) rad)
}

/// Converts unit-bearing right/forward coordinates into a position in meters.
pub const fn point(right: Length, forward: Length) -> DVec2 {
    DVec2::new(right.value, forward.value)
}

/// Mathematical rotation operator, distinct from a robot's forward direction.
pub fn rotation(angle: Angle) -> DVec2 {
    let (sin, cos) = libm::sincos(angle.value);
    DVec2::new(cos, sin)
}

/// Pose of the chassis center of rotation in a fixed surveyed field frame.
/// The Origin is that point in the chassis frame. Heading zero faces field +Y;
/// positive yaw turns left about +Z. Length is metres, heading radians.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Pose {
    pub position: DVec2,
    pub heading: Angle,
}

impl Pose {
    /// Creates a pose from a right/forward position in meters and a CCW heading.
    pub const fn new(position: DVec2, heading: Angle) -> Self {
        Self { position, heading }
    }

    pub fn is_finite(self) -> bool {
        self.position.is_finite() && self.heading.value.is_finite()
    }

    pub fn transform_point(self, point: DVec2) -> DVec2 {
        self.position + rotation(self.heading).rotate(point)
    }

    pub fn to_local(self, point: DVec2) -> DVec2 {
        rotation(-self.heading).rotate(point - self.position)
    }

    /// Interpolate positions and follow the shortest angular displacement.
    pub fn interpolate(self, end: Self, fraction: f64) -> Self {
        let delta = wrap_heading(end.heading - self.heading);
        let heading = wrap_heading(self.heading + delta * fraction);
        Self::new(self.position.lerp(end.position, fraction), heading)
    }

    /// Expresses this field pose relative to a surveyed origin and its initial
    /// right/forward orientation. Units and positive yaw convention are unchanged.
    pub fn in_frame(self, origin: Pose) -> Self {
        Self {
            position: origin.to_local(self.position),
            heading: wrap_heading(self.heading - origin.heading),
        }
    }

    /// Integrates a constant body twist over one sample using the SE(2) exponential.
    pub fn integrate(self, delta: BodyDelta) -> Self {
        let angle = delta.heading.value;
        if delta.translation == DVec2::ZERO && angle.is_finite() && self.is_finite() {
            return Self {
                position: self.position,
                heading: wrap_heading(self.heading + delta.heading),
            };
        }
        if angle == 0.0 && self.is_finite() && delta.translation.is_finite() {
            return Self {
                position: self.transform_point(delta.translation),
                heading: wrap_heading(self.heading),
            };
        }
        let (sinc, cosc) = twist_coefficients(angle);
        let local = DVec2::new(sinc, cosc).rotate(delta.translation);
        Self {
            position: self.transform_point(local),
            heading: wrap_heading(self.heading + delta.heading),
        }
    }
}

/// Coefficients of the SE(2) exponential. On the small-angle interval the
/// omitted terms are bounded by 0.05^8/9! and 0.05^9/10!, respectively.
/// Horner evaluation also avoids cancellation in (1 - cos(angle)) / angle.
#[inline]
fn twist_coefficients(angle: f64) -> (f64, f64) {
    if angle.abs() <= 0.05 {
        let x2 = angle * angle;
        (
            1.0 + x2 * (-1.0 / 6.0 + x2 * (1.0 / 120.0 - x2 / 5040.0)),
            angle * (0.5 + x2 * (-1.0 / 24.0 + x2 * (1.0 / 720.0 - x2 / 40320.0))),
        )
    } else {
        let (sin, cos) = libm::sincos(angle);
        (sin / angle, (1.0 - cos) / angle)
    }
}

/// Integrated right (+X), forward (+Y), and CCW angular travel over one sample.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct BodyDelta {
    pub translation: DVec2,
    pub heading: Angle,
}

impl BodyDelta {
    pub fn is_finite(self) -> bool {
        self.translation.is_finite() && self.heading.value.is_finite()
    }
}

/// Converts body velocities to left and right wheel velocities, in meters per second.
pub fn wheel_speeds(
    linear: Velocity,
    angular: AngularVelocity,
    track_width: Length,
) -> [Velocity; 2] {
    let turn: Velocity = Velocity::new::<meter_per_second>(angular.value * track_width.value * 0.5);
    [linear - turn, linear + turn]
}

/// Intersections along a directed segment, with each root bounded to [0, 1].
pub fn circle_segment_fractions(
    center: DVec2,
    radius: Length,
    start: DVec2,
    end: DVec2,
) -> [Option<f64>; 2] {
    let radius = radius.value;
    let offset = start - center;
    let segment = end - start;
    let length_squared = segment.length_squared();
    let projection = offset.dot(segment);
    let discriminant =
        projection * projection - length_squared * (offset.length_squared() - radius * radius);
    if length_squared <= 0.0 || discriminant < 0.0 {
        return [None; 2];
    }
    let root = crate::numeric::sqrt(discriminant);
    [-root, root].map(|root| {
        let fraction = (-projection + root) / length_squared;
        (0.0..=1.0).contains(&fraction).then_some(fraction)
    })
}

/// Signed curvature of the tangent arc from robot origin to a local target.
pub fn pursuit_curvature(target: DVec2) -> f64 {
    let distance_squared = target.length_squared();
    if distance_squared > 1e-12 {
        -2.0 * target.x / distance_squared
    } else {
        0.0
    }
}
