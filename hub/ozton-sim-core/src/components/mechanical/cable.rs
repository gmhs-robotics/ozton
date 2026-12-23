//! Continuous, massless lines over frictionless pulleys with fixed contact points.
//! Positions are authored on the supports, so a pulley may ride on another stage.
use serde::{Deserialize, Serialize};

use crate::engineering::cable;

mod installed;
mod route;
mod slide;

pub(crate) use installed::InstalledCable;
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
                cable::MONOFILAMENT_DIAMETER_IN * crate::spec::INCH_M,
                cable::MONOFILAMENT_MODULUS_PA,
                cable::MONOFILAMENT_BREAKING_LOAD_LBF * 4.448_221_615_260_5,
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
    pub start: String,
    #[serde(default)]
    pub pulleys: Vec<Pulley>,
    pub end: String,
    /// Unstretched line outside the drum at the initial pose, including wraps.
    pub length_m: f64,
    #[serde(default)]
    pub rope: Rope,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub winch: Option<Winch>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pulley {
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
    /// By default positive revolute travel takes in line.
    #[serde(default)]
    pub reverse: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CableState {
    pub path_m: f64,
    pub slack_m: f64,
    pub tension_n: f64,
    pub broken: bool,
    /// One-based positions in the original pulley list, in order of release.
    pub derailed: Vec<usize>,
}
