//! Continuous, compliant silicone treads, including wheels fixed to an arm.
mod catalog;

use serde::{Deserialize, Serialize};

use crate::{CadWheelSpec, ColliderShape, SimRobotSpec, engineering::flex, spec::INCH_M};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlexWheel {
    pub shore_a: u8,
    /// Closed CAD volume excludes the cutouts between the spokes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rubber_volume_m3: Option<f64>,
}

impl CadWheelSpec {
    pub fn is_flex_wheel(&self) -> bool {
        self.flex_shore_a.is_some()
            || self.rubber_volume_m3.is_some()
            || FlexWheel::is_family(self.name.rsplit(" / ").next().unwrap_or_default())
    }

    pub fn flex_wheel(&self) -> Option<FlexWheel> {
        let shore_a = self
            .flex_shore_a
            .or_else(|| FlexWheel::detect(self.name.rsplit(" / ").next()?).map(|w| w.shore_a))?;
        Some(FlexWheel {
            shore_a,
            rubber_volume_m3: self.rubber_volume_m3,
        })
    }
}

impl FlexWheel {
    pub const RANGE: std::ops::RangeInclusive<u8> = 20..=80;

    /// Escape each path segment as in JSON Pointer so identical parts and
    /// IDs containing a slash can each have independent measurements.
    pub fn key(path: &[String]) -> String {
        path.iter()
            .map(|s| s.replace('~', "~0").replace('/', "~1"))
            .collect::<Vec<_>>()
            .join("/")
    }

    pub(crate) fn validate(self, id: &str, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        let mut matches = robot
            .bodies
            .iter()
            .flat_map(|b| &b.colliders)
            .filter(|c| !c.occurrence.is_empty() && Self::key(&c.occurrence) == id);
        if let Some(c) = matches.next()
            && !c.is_sensor
            && matches.next().is_none()
            && let ColliderShape::Cylinder {
                radius_m,
                half_height_m,
            } = c.shape
            && radius_m > hub_radius(radius_m)
            && half_height_m > 0.
            && Self::RANGE.contains(&self.shore_a)
            && self
                .rubber_volume_m3
                .is_none_or(|v| v.is_finite() && v > 0.)
        {
            return Ok(());
        }
        Err(
            format!("invalid flex wheel {id}, expected one tread cylinder and 20–80 Shore A")
                .into(),
        )
    }

    pub fn tread(self, radius: f64, width: f64) -> Tread {
        let hub = hub_radius(radius);
        let annulus = std::f64::consts::PI * (radius.powi(2) - hub.powi(2)) * width;
        let fill = self.rubber_volume_m3.map_or(1., |v| (v / annulus).min(1.));
        // Gent's indentation correlation, converted from MPa to Pa.
        let s = f64::from(self.shore_a);
        let modulus = flex::MODULUS_SCALE_PA * (flex::MODULUS_OFFSET + flex::MODULUS_SLOPE * s)
            / (flex::MODULUS_DIVISOR
                * (flex::MODULUS_DENOMINATOR_OFFSET - flex::MODULUS_DENOMINATOR_SLOPE * s));
        // Approximate the slotted web as bending-dominated in its plane
        // (beam stiffness varies with the cube of ligament thickness).
        let stroke = radius - hub;
        Tread {
            radius,
            width,
            stroke,
            scale: modulus * fill.powi(3) * width / stroke,
        }
    }
}

// Small wheels accept a 1/2" hex adapter. Large wheels fit the 1-1/8" VersaHub.
fn hub_radius(radius: f64) -> f64 {
    if radius >= flex::LARGE_HUB_THRESHOLD_IN * INCH_M {
        flex::LARGE_HUB_DIAMETER_IN * INCH_M / 2.
    } else {
        flex::SMALL_HUB_WIDTH_IN * INCH_M / 3_f64.sqrt()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Tread {
    pub radius: f64,
    pub width: f64,
    pub stroke: f64,
    scale: f64,
}

impl Tread {
    /// Integrate an elastic foundation over the flattened circular segment.
    /// The derivative of segment area with respect to indentation is its chord.
    pub fn response(self, depth: f64) -> (f64, f64) {
        let x = depth.clamp(0., self.stroke);
        let r = self.radius;
        let half_chord = (x * (2. * r - x)).sqrt();
        let area = r * r * libm::atan2(half_chord, r - x) - (r - x) * half_chord;
        (self.scale * area.max(0.), self.scale * 2. * half_chord)
    }
}

impl FlexWheel {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, flex) in profiles {
            flex.validate(id, robot)?;
        }
        Ok(())
    }
}
