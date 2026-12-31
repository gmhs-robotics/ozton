//! Monotonic geometric progress along a path.

use glam::DVec2;
use uom::si::f64::Length;

use super::Path;
use crate::geometry::circle_segment_fractions;

#[derive(Debug)]
pub struct Progress<'path> {
    path: &'path Path,
    distance: f64,
    segment: usize,
}

impl<'path> Progress<'path> {
    pub fn new(path: &'path Path) -> Self {
        Self {
            path,
            distance: 0.0,
            segment: 0,
        }
    }

    pub fn path(&self) -> &'path Path {
        self.path
    }

    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Initialize another controller at a measured arc-length handoff.
    pub fn seek(&mut self, distance: f64) {
        self.distance = distance.clamp(0.0, self.path.end().distance);
        self.segment = self
            .path
            .samples()
            .partition_point(|s| s.distance <= self.distance)
            .saturating_sub(1);
    }

    /// Advances within a bounded local window to disambiguate crossing paths.
    pub fn update(&mut self, position: DVec2, advance_limit: Length) {
        let path = self.path;
        let maximum = self.distance + advance_limit.value.max(0.0);
        let start = path.samples[self.segment];
        let current = path
            .samples
            .get(self.segment + 1)
            .map_or(start.pose.position, |end| {
                let fraction = (self.distance - start.distance) / (end.distance - start.distance);
                start.pose.position.lerp(end.pose.position, fraction)
            });
        let mut best_error = position.distance_squared(current);
        let mut best_distance = self.distance;
        for pair in path.samples[self.segment..].windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if a.distance > maximum {
                break;
            }
            let segment = b.pose.position - a.pose.position;
            let length = b.distance - a.distance;
            let lower = if self.distance <= a.distance {
                0.0
            } else {
                ((self.distance - a.distance) / length).min(1.0)
            };
            let upper = if maximum >= b.distance {
                1.0
            } else {
                ((maximum - a.distance) / length).clamp(lower, 1.0)
            };
            let projection = ((position - a.pose.position).dot(segment) / segment.length_squared())
                .clamp(lower, upper);
            let error = position.distance_squared(a.pose.position + segment * projection);
            if error < best_error {
                best_error = error;
                best_distance = a.distance + projection * length;
            }
        }
        self.distance = best_distance;
        while path
            .samples
            .get(self.segment + 1)
            .is_some_and(|point| point.distance <= self.distance)
        {
            self.segment += 1;
        }
    }

    /// First forward circle exit, with a minimum arc lead during lateral recovery.
    pub fn lookahead(&self, position: DVec2, radius: f64) -> DVec2 {
        let path = self.path;
        let anchor = path.at_distance(crate::qty!((self.distance) m)).pose;
        // Near tangency the circle exit collapses sideways, then jumps a full
        // radius forward when the circle misses. A 30° approach on a straight
        // needs sqrt(3) times the lateral error. Bound it to keep recovery local.
        let lead =
            (crate::numeric::sqrt(3.0) * anchor.to_local(position).x.abs()).min(2.0 * radius);
        let ahead = |distance| {
            path.at_distance(crate::qty!((self.distance + distance) m))
                .pose
                .position
        };
        if lead >= radius {
            return ahead(lead);
        }
        // Bound the search in metres, not samples: dense host-generated paths
        // must not shorten the geometric lookahead at speed.
        let maximum = self.distance + position.distance(anchor.position) + 2.0 * radius;
        for pair in path.samples[self.segment..].windows(2) {
            if pair[0].distance > maximum {
                break;
            }
            let (a, b) = (pair[0], pair[1]);
            let [_, exit] = circle_segment_fractions(
                position,
                crate::qty!((radius) m),
                a.pose.position,
                b.pose.position,
            );
            if let Some(exit) = exit {
                let distance = a.distance + (b.distance - a.distance) * exit;
                if distance < self.distance {
                    continue;
                }
                if distance < self.distance + lead {
                    return ahead(lead);
                }
                return a.pose.position.lerp(b.pose.position, exit);
            }
        }
        ahead(radius)
    }
}

#[cfg(all(test, not(target_os = "vexos")))]
#[test]
fn lateral_recovery_is_continuous_at_tangency_and_stays_local() {
    use crate::{
        path::{Limits, PathBuilder},
        qty,
    };

    let path = PathBuilder::new(DVec2::ZERO, qty!(0.01 m))
        .line_to(DVec2::Y)
        .build(Limits::from_array([0.3, 0.5, 0.5, 0.8, 2., 0.8, 0.8]))
        .unwrap();
    let mut progress = Progress::new(&path);
    progress.seek(0.4);
    let lead = |offset| progress.lookahead(DVec2::new(offset, 0.4), 0.16).y - 0.4;
    assert!((lead(0.0) - 0.16).abs() < 1e-9);
    assert!((lead(0.159999) - lead(0.160001)).abs() < 1e-5);
    assert!(lead(0.192) > 0.192);
    assert_eq!(lead(-0.192), lead(0.192));
    assert!(lead(1.) <= 0.32 + 1e-9);
    assert_eq!(progress.distance(), 0.4);
    progress.seek(0.95);
    assert_eq!(progress.lookahead(DVec2::new(0.192, 0.95), 0.16), DVec2::Y);
}
