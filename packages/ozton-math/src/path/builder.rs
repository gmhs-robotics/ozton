//! Host-only composable path geometry. Firmware consumes precomputed samples.
use alloc::{vec, vec::Vec};

use glam::DVec2;
use uom::si::f64::{Angle, Length};

use super::{Limits, MAX_POINTS, Path, PathError, Waypoint};

pub struct PathBuilder {
    points: Vec<Waypoint>,
    spacing: f64,
    error: Option<PathError>,
}

impl PathBuilder {
    pub fn new(start: DVec2, spacing: Length) -> Self {
        Self {
            points: vec![Waypoint::new(start, 1.0)],
            spacing: spacing.value,
            error: None,
        }
    }

    fn last(&self) -> DVec2 {
        self.points[self.points.len() - 1].position
    }

    fn append(&mut self, length: f64, mut sample: impl FnMut(f64, bool) -> DVec2) {
        if self.error.is_some() {
            return;
        }
        if !length.is_finite() || length <= 0.0 || !self.spacing.is_finite() || self.spacing <= 0.0
        {
            self.error = Some(PathError::InvalidPoint(self.points.len()));
            return;
        }
        let count = libm::ceil(length / self.spacing) as usize;
        if count > MAX_POINTS - self.points.len() {
            self.error = Some(PathError::TooManyPoints);
            return;
        }
        for i in 1..=count {
            self.points.push(Waypoint::new(
                sample(i as f64 / count as f64, i == count),
                1.0,
            ));
        }
    }

    pub fn line_to(mut self, end: DVec2) -> Self {
        let start = self.last();
        // Preserve exactly constant coordinates on axis-aligned departures.
        // Weighted-endpoint interpolation can introduce tiny artificial yaw
        // changes that invalidate flush-wall clearance.
        self.append(start.distance(end), |t, last| {
            if last {
                end
            } else {
                start + (end - start) * t
            }
        });
        self
    }

    pub fn cubic_to(mut self, b: DVec2, c: DVec2, d: DVec2) -> Self {
        let a = self.last();
        let length = a.distance(b) + b.distance(c) + c.distance(d);
        self.append(length, |t, _| {
            let u = 1.0 - t;
            a * (u * u * u) + b * (3.0 * u * u * t) + c * (3.0 * u * t * t) + d * (t * t * t)
        });
        self
    }

    /// Circle about a field point, signed CCW sweep; supports multiple laps.
    pub fn arc_about(mut self, center: DVec2, sweep: Angle) -> Self {
        let start = self.last();
        let radial = start - center;
        let radians = sweep.value;
        let turns = radians / core::f64::consts::TAU;
        let full_turn = (turns - libm::round(turns)).abs() < 1e-10;
        self.append(radial.length() * radians.abs(), |t, end| {
            if end && full_turn {
                start
            } else {
                let (sin, cos) = libm::sincos(radians * t);
                center
                    + DVec2::new(
                        radial.x * cos - radial.y * sin,
                        radial.x * sin + radial.y * cos,
                    )
            }
        });
        self
    }

    pub fn build(self, limits: Limits) -> Result<Path, PathError> {
        if let Some(error) = self.error {
            return Err(error);
        }
        Path::new(&self.points, limits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axis_aligned_line_preserves_constant_coordinate() {
        let start = DVec2::new(1.623_014_178_4, -0.956_31);
        let end = DVec2::new(1.524, start.y);
        let path = PathBuilder::new(start, crate::qty!(0.24 in)).line_to(end);
        assert!(path.points.iter().all(|point| point.position.y == start.y));
        assert_eq!(path.last(), end);
    }
}
