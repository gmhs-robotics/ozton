//! Compliant silicone treads, including wheels fixed to an arm.
mod pads;
pub use pads::Pads;
use serde::{Deserialize, Serialize};

use crate::{CadWheelSpec, ColliderShape, SimRobotSpec, engineering::flex, spec::INCH_M};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlexWheel {
    pub shore_a: u8,
    /// Closed CAD volume excludes the cutouts between the spokes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rubber_volume_m3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pads: Option<Pads>,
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
            pads: None,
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
            && self.pads.is_none_or(Pads::valid)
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
            pads: self.pads,
            scale: modulus * fill.powi(3) * width / stroke,
        }
    }
}

// Small wheels accept a 3/8" hex adapter. Large wheels fit the 1-1/8" VersaHub.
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
    pads: Option<Pads>,
}

impl Tread {
    pub fn facing(mut self, angle: f64) -> Self {
        if let Some(pads) = &mut self.pads {
            pads.center_rad -= angle;
        }
        self
    }

    pub fn pressure_offset(self, depth: f64) -> f64 {
        let Some(pads) = self.pads else { return 0. };
        let x = depth.clamp(0., self.stroke);
        let r = self.radius;
        let half_chord = (x * (2. * r - x)).sqrt();
        let (area, _, moment) = pads.segment(r, r - x, libm::atan2(half_chord, r - x));
        if area <= f64::EPSILON {
            return 0.;
        }
        (moment / area).clamp(-half_chord, half_chord)
    }

    /// Integrate an elastic foundation over the flattened circular segment.
    /// The derivative of segment area with respect to indentation is its chord.
    pub fn response(self, depth: f64) -> (f64, f64) {
        let x = depth.clamp(0., self.stroke);
        let r = self.radius;
        let half_chord = (x * (2. * r - x)).sqrt();
        let angle = libm::atan2(half_chord, r - x);
        if let Some(pads) = self.pads {
            let (area, chord, _) = pads.segment(r, r - x, angle);
            return (self.scale * area, self.scale * chord);
        }
        let area = r * r * angle - (r - x) * half_chord;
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

#[test]
fn straight_flex_travel_ends_at_the_hex_corners() {
    // Corner radii measured from the straight-wheel CAD meshes, independent
    // of the nominal across-flats dimension used by the model.
    for (sku, radius) in [("217-6350", 0.0206375), ("217-6353", 0.0254)] {
        let wheel = FlexWheel::detect(sku).expect("stock straight Flex wheel");
        let tread = wheel.tread(radius, 0.0127);
        assert!((radius - tread.stroke - 0.005485).abs() < 0.000020);
    }
    let large = FlexWheel::detect("217-6447").expect("stock large Flex wheel");
    let radius = 1.5 * INCH_M;
    assert!((radius - large.tread(radius, 0.0127).stroke - 0.5625 * INCH_M).abs() < 1e-9);
}

// Old straight Flex Wheels and https://www.vexrobotics.com/compression-wheels.html
// VEX relabeled medium 45A stock as 40A. A measured override always wins.
fn product(label: &str) -> Option<(f64, u8)> {
    label
        .split(|c: char| !c.is_ascii_digit() && c != '-')
        .find_map(|sku| {
            flex::SIZES
                .iter()
                .find(|row| row.0 == sku.trim_matches('-'))
                .and_then(|&(_, diameter, shore)| Some((diameter, u8::try_from(shore).ok()?)))
        })
}

impl FlexWheel {
    pub fn catalog_radius_m(label: &str) -> Option<f64> {
        product(label).map(|(d, _)| d * INCH_M / 2.)
    }

    pub fn is_family(label: &str) -> bool {
        let name = label.to_ascii_lowercase();
        (name.contains("wheel") && (flex::ALIASES.iter().any(|alias| name.contains(alias))))
            || product(label).is_some()
    }

    pub fn detect(label: &str) -> Option<Self> {
        if !Self::is_family(label) {
            return None;
        }
        let lower = label.to_ascii_lowercase();
        let words: Vec<_> = lower
            .split(|c: char| !c.is_ascii_alphanumeric())
            .filter(|s| !s.is_empty())
            .collect();
        let marked = words.iter().enumerate().find_map(|(i, word)| {
            let value = word
                .strip_suffix('a')
                .or_else(|| {
                    (matches!(words.get(i + 1), Some(&"a" | &"durometer" | &"shore"))
                        || matches!(
                            i.checked_sub(1).and_then(|j| words.get(j)),
                            Some(&"durometer" | &"shore" | &"a")
                        ))
                    .then_some(*word)
                })?
                .parse::<u8>()
                .ok()?;
            Self::RANGE.contains(&value).then_some(value)
        });
        // Retain the original marking on older medium wheels.
        let shore_a = marked.or_else(|| product(label).map(|(_, s)| s))?;
        Some(Self {
            shore_a,
            rubber_volume_m3: None,
            pads: None,
        })
    }
}
