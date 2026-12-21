//! Tracking-wheel correction relative to The Origin in the right/forward frame.
use glam::DVec2;
use uom::si::f64::{Angle, Length};

use crate::geometry::BodyDelta;

/// Forward wheel: (forward-positive travel, X-right position from The Origin).
/// Lateral wheel: (right-positive travel, Y-forward position from The Origin).
/// Pure CCW rotation produces forward travel X·yaw and right travel -Y·yaw.
pub fn body_delta(
    forward: (Length, Length),
    lateral: Option<(Length, Length)>,
    heading: Angle,
) -> BodyDelta {
    BodyDelta {
        translation: DVec2::new(
            lateral.map_or(0.0, |(travel, offset)| {
                travel.value + offset.value * heading.value
            }),
            forward.0.value - forward.1.value * heading.value,
        ),
        heading,
    }
}
