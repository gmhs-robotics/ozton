//! Closed elastic loop between attachment points on two rigid bodies.

use serde::{Deserialize, Serialize};

use crate::{CadConnector, SimRobotSpec};

mod installed;
mod loop_geometry;
pub mod models;
pub mod net;
pub(crate) use installed::InstalledBand;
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
    pub fn validate_curve(&self) -> Result<(), crate::SimulationError> {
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
    ) -> Result<[&'a CadConnector; 2], crate::SimulationError> {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uses_measured_tension_and_goes_slack() {
        let band = RubberBand {
            anchors: ["frame".into(), "pod".into()],
            route: None,
            spec: None,
            tension_curve: vec![
                TensionSample {
                    spacing_m: 0.125,
                    tension_n: 0.0,
                },
                TensionSample {
                    spacing_m: 0.25,
                    tension_n: 10.0,
                },
                TensionSample {
                    spacing_m: 0.5,
                    tension_n: 12.0,
                },
            ],
        };
        assert!(band.validate_curve().is_ok());
        for (spacing, force) in [
            (0.0, 0.0),
            (0.125, 0.0),
            (0.1875, 5.0),
            (0.375, 11.0),
            (0.75, 12.0),
        ] {
            assert_eq!(band.tension_at(spacing), force);
        }
    }
}
