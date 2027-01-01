//! Closed elastic loop between attachment points on two rigid bodies.

use serde::{Deserialize, Serialize};

use crate::{CadConnector, SimRobotSpec};

mod installed;
mod loop_geometry {
    use std::f64::consts::PI;

    use rapier3d_f64::prelude::Vector;

    use super::{RubberBand, RubberBandModel};

    pub(super) const SPAN_SEGMENTS: usize = crate::SimFidelity::ultra().band_segments();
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

        pub(super) fn centerline(
            self,
            [a, b]: [Vector; 2],
            reference_right: Vector,
        ) -> Vec<Vector> {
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
}
pub mod models;
pub mod net;
pub use installed::InstalledBand;
pub use loop_geometry::LoopGeometry;
pub use models::{RubberBandBrand, RubberBandCatalogEntry, RubberBandModel, RubberBandSpec};

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct TensionSample {
    pub spacing_m: f64,
    pub tension_n: f64,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RubberBand {
    pub anchors: [String; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub route: Option<net::RoutedLoop>,
    /// Optional catalog model (`VEX #32/#64` or `Office Depot #64`) that generated `tension_curve`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spec: Option<RubberBandSpec>,
    pub tension_curve: Vec<TensionSample>,
}

impl RubberBand {
    /// Construct a rubber band from a catalog model (`VEX #32/#64`, `Office Depot #64`, etc.).
    pub fn from_spec(anchors: [String; 2], spec: RubberBandSpec) -> Self {
        Self {
            anchors,
            route: None,
            spec: Some(spec),
            tension_curve: spec.tension_curve(),
        }
    }

    /// Regenerate `tension_curve` from a catalog spec while preserving anchor bindings.
    pub fn apply_spec(&mut self, spec: RubberBandSpec) {
        self.spec = Some(spec);
        self.tension_curve = spec.tension_curve();
    }
    pub fn validate_curve(&self) -> Result<(), crate::ModelError> {
        let curve = &self.tension_curve;
        if curve.len() < 2 || curve[0].tension_n != 0.0 {
            return Err(
                "Enter a zero-force slack spacing and at least one stretched measurement.".into(),
            );
        }
        if curve.iter().any(|sample| {
            !sample.spacing_m.is_finite()
                || sample.spacing_m < 0.0
                || !sample.tension_n.is_finite()
                || sample.tension_n < 0.0
        }) || curve.windows(2).any(|pair| {
            pair[0].spacing_m >= pair[1].spacing_m || pair[0].tension_n > pair[1].tension_n
        }) {
            return Err(
                "Spacing must increase and pulling force must stay level or increase.".into(),
            );
        }
        if curve.last().is_some_and(|sample| sample.tension_n == 0.0) {
            return Err("Enter at least one positive pulling force.".into());
        }
        Ok(())
    }

    /// Piecewise-linear force. Hold the last measured force beyond the measured range.
    pub fn tension_at(&self, spacing_m: f64) -> f64 {
        let curve = &self.tension_curve;
        let next = curve.partition_point(|sample| sample.spacing_m < spacing_m);
        match next {
            0 => 0.0,
            i if i == curve.len() => curve[i - 1].tension_n,
            i => {
                let (a, b) = (curve[i - 1], curve[i]);
                let fraction = (spacing_m - a.spacing_m) / (b.spacing_m - a.spacing_m);
                a.tension_n + fraction * (b.tension_n - a.tension_n)
            }
        }
    }

    pub fn attachment_points<'a>(
        &self,
        robot: &'a SimRobotSpec,
    ) -> Result<[&'a CadConnector; 2], crate::ModelError> {
        let find = |id: &str| {
            robot
                .cad
                .iter()
                .flat_map(|cad| &cad.connectors)
                .find(|anchor| {
                    anchor.id == id
                        && anchor.position_body_m.iter().all(|value| value.is_finite())
                        && robot.bodies.iter().any(|body| body.id == anchor.body_id)
                })
                .ok_or_else(|| format!("missing attachment point {id}"))
        };
        let a = find(&self.anchors[0])?;
        let b = find(&self.anchors[1])?;
        if a.body_id == b.body_id {
            return Err("attachment points belong to the same rigid body".into());
        }
        Ok([a, b])
    }
}

impl RubberBand {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, band) in profiles {
            band.validate_curve()
                .map_err(|error| format!("rubber band {id}: {error}"))?;
            if let Some(route) = &band.route {
                let model = band
                    .spec
                    .ok_or_else(|| format!("rubber band {id}: routed loops need a catalog model"))?
                    .model;
                route
                    .geometry(robot, model)
                    .and_then(|geometry| geometry.validate_stretch(model))
                    .map_err(|error| format!("rubber band {id}: {error}"))?;
            } else {
                band.attachment_points(robot)
                    .map_err(|error| format!("rubber band {id}: {error}"))?;
            }
        }
        Ok(())
    }
}
