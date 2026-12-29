//! Continuous massless lines over point guides, fixed wraps and round CAD supports.
use serde::{Deserialize, Serialize};

use crate::{SimRobotSpec, engineering::monofilament_80lb as cable};

mod contact_path;
mod geometry;
mod installed;
mod path;
mod pose;
mod segments;
mod terminal;
pub use path::CablePath;
mod pull;
pub use pull::Pull;
pub mod route;
mod slide;
mod support;

pub use installed::InstalledCable;
pub use slide::LinearSlide;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Rope {
    #[default]
    Monofilament80lb,
    Custom {
        diameter_m: f64,
        young_modulus_pa: f64,
        breaking_force_n: f64,
    },
}

impl Rope {
    /// Diameter, effective tensile modulus, rated breaking force, in SI.
    /// The preset's modulus is an estimate. See the simulator component guide.
    pub fn properties(self) -> (f64, f64, f64) {
        match self {
            Self::Monofilament80lb => (
                cable::DIAMETER_IN * crate::spec::INCH_M,
                cable::MODULUS_PA,
                cable::BREAKING_LOAD_LBF * 4.448_221_615_260_5,
            ),
            Self::Custom {
                diameter_m,
                young_modulus_pa,
                breaking_force_n,
            } => (diameter_m, young_modulus_pa, breaking_force_n),
        }
    }

    fn axial_rigidity(self) -> f64 {
        let (diameter, modulus, _) = self.properties();
        modulus * std::f64::consts::FRAC_PI_4 * diameter.powi(2)
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cable {
    /// Drawn routes infer round ends and use the configured starting pose.
    #[serde(default)]
    pub selected_only: bool,
    /// Selected round supports that can intercept a free span.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub spacers: Vec<String>,
    /// Use a round profile at this end. A centered mate takes its tie from the initial span.
    #[serde(default)]
    pub surface_start: bool,
    #[serde(default)]
    pub surface_end: bool,
    /// Body-local rim attachment and the side chosen while pulling the line.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_tie: Option<Tie>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end_tie: Option<Tie>,
    pub start: String,
    #[serde(default)]
    pub pulleys: Vec<Pulley>,
    pub end: String,
    /// Total unstretched length including all turns on both ends.
    pub length_m: f64,
    #[serde(default)]
    pub rope: Rope,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    /// Legacy project metadata. Only the actual surface participates in dynamics.
    pub winch: Option<Winch>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pulley {
    /// Rotation around the imported cylinder axis, in route order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub winding: Option<Winding>,
    /// Use just the entry for an ideal point guide. For a fixed wrap, specify
    /// both tangent points on the same support and the arc length between them.
    pub entry: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit: Option<String>,
    #[serde(default)]
    pub wrap_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub release: Option<Release>,
}

/// Empirical retention envelope for this pulley and routing. None means captive.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Release {
    pub slack_m: f64,
    pub duration_s: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Winch {
    pub joint: String,
    pub radius_m: f64,
    /// Retained for round trips with older files. The drawn route sets direction.
    #[serde(default)]
    pub reverse: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CableState {
    /// Last resolved path and slack. Check `unresolved` before using these as measurements.
    pub path_m: f64,
    pub slack_m: f64,
    pub tension_n: f64,
    pub broken: bool,
    /// The solver could not resolve this sample. Retry on the next physics step.
    #[serde(default)]
    pub unresolved: bool,
    /// One-based positions in the original pulley list, in order of release.
    pub derailed: Vec<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Winding {
    Positive,
    Negative,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tie {
    pub radial: [f64; 3],
    /// Continuous arc at the tie, including full turns. Zero is a direct span.
    #[serde(default)]
    pub wrap_rad: f64,
    pub winding: Option<Winding>,
}

impl Cable {
    /// Taut path at the configured initial pose, including all contact arcs.
    pub fn initial_path_m(&self, robot: &SimRobotSpec) -> Result<f64, crate::ModelError> {
        CablePath::new(self, robot)?.length_m()
    }

    pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        let (diameter, modulus, strength) = self.rope.properties();
        if [
            diameter,
            modulus,
            strength,
            self.length_m,
            self.rope.axial_rigidity() / self.length_m,
        ]
        .iter()
        .any(|&x| !x.is_finite() || x <= 0.0)
        {
            return Err(
                "length, diameter, modulus and breaking force must be positive and finite".into(),
            );
        }
        if self
            .spacers
            .iter()
            .enumerate()
            .any(|(i, id)| id == &self.start || id == &self.end || self.spacers[..i].contains(id))
        {
            return Err("Choose distinct endpoints and spacers.".into());
        }
        self.initial_path_m(robot)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tie_tests;
#[cfg(test)]
mod winding_tests;
