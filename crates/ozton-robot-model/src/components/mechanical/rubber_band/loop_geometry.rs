use std::f64::consts::PI;

use rapier3d_f64::prelude::Vector;

use super::{RubberBand, RubberBandModel};

pub(super) const SPAN_SEGMENTS: usize = crate::SimFidelity::realistic().band_segments();
pub(super) const SPAN_POINTS: usize = SPAN_SEGMENTS + 1;

/// Two flexible spans, joined across the mounting points at both ends. The points run around
/// the perimeter in order. The simulated cross section is equivalent in area to the installed
/// parallel strands, including additional wraps.
#[derive(Clone, Copy)]
pub struct LoopGeometry {
    pub radius_m: f64,
    pub slack_spacing_m: f64,
}

impl RubberBand {
    pub fn loop_geometry(&self) -> LoopGeometry {
        // Custom curves have no dimensional information. Use the standard #64 section.
        let model = self
            .spec
            .map_or(RubberBandModel::OfficeDepot64Crepe, |s| s.model);
        let entry = model.entry();
        let strands = self.spec.map_or(1.0, |spec| {
            f64::from(spec.effective_count()) * f64::from(spec.effective_wraps())
        });
        LoopGeometry {
            radius_m: (entry.width_m * entry.thickness_m * strands / PI).sqrt(),
            slack_spacing_m: self
                .tension_curve
                .iter()
                .take_while(|sample| sample.tension_n == 0.0)
                .last()
                .map_or(0.0, |sample| sample.spacing_m),
        }
    }
}

impl LoopGeometry {
    /// Initial centerline in a Z-up frame. `reference_right` follows the first attachment body.
    pub fn points(self, anchors: [[f64; 3]; 2], reference_right: [f64; 3]) -> Vec<[f64; 3]> {
        self.centerline(anchors.map(Vector::from), reference_right.into())
            .into_iter()
            .map(|point| point.to_array())
            .collect()
    }

    pub(super) fn centerline(self, [a, b]: [Vector; 2], reference_right: Vector) -> Vec<Vector> {
        let axis = (b - a).normalize_or(Vector::Y);
        let perpendicular = |v: Vector| v - axis * axis.dot(v);
        let side = perpendicular(reference_right).normalize_or(axis.any_orthonormal_vector());
        let down = perpendicular(-Vector::Z).normalize_or(side.cross(axis));
        // The mates specify centers only. Leave one diameter between parallel runs at the
        // mounts, where they turn around an implicit support.
        let offset = side * self.radius_m;
        let span = |start: Vector, end: Vector, sag: f64, i: usize| {
            let t = i as f64 / SPAN_SEGMENTS as f64;
            start.lerp(end, t) + down * (4.0 * sag * t * (1.0 - t))
        };
        let length = |sag| {
            (0..SPAN_SEGMENTS)
                .map(|i| span(a, b, sag, i).distance(span(a, b, sag, i + 1)))
                .sum::<f64>()
        };
        let mut sag = 0.0;
        if a.distance(b) < self.slack_spacing_m {
            // Solve for the installed relaxed length using the same polyline as the solver.
            let (mut low, mut high) = (0.0, self.slack_spacing_m / 2.0);
            for _ in 0..32 {
                let mid = (low + high) * 0.5;
                if length(mid) < self.slack_spacing_m {
                    low = mid;
                } else {
                    high = mid;
                }
            }
            sag = low;
        }
        (0..SPAN_POINTS)
            .map(|i| span(a + offset, b + offset, sag, i))
            .chain((0..SPAN_POINTS).map(|i| span(b - offset, a - offset, sag, i)))
            .collect()
    }
}
