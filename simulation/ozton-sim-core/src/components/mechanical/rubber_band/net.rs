//! Closed-loop bands seated in diametrically opposed sprocket grooves.

use rapier3d_f64::prelude::{Rotation, Vector};
use serde::{Deserialize, Serialize};

use super::{RubberBand, RubberBandModel, RubberBandSpec};
use crate::{
    CadConnector, ColliderShape, ColliderSpec, ColliderSurface, SimRobotSpec, engineering::bands,
};

/// Allowed length mismatch for measuring and installing CAD groove pairs.
pub const CAD_TOLERANCE_M: f64 = 0.0001;

/// A pair of reference grooves on the outside face of one sprocket.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SprocketGrooves {
    pub grooves: [String; 2],
    pub teeth: u16,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RubberBandNet {
    pub sprockets: [SprocketGrooves; 2],
    pub model: RubberBandModel,
    /// Number of closed loops, each occupying two grooves per sprocket.
    pub count: u16,
    pub shaft_clearance_m: f64,
}

/// One closed loop supported by a rigid rotor, at a specific groove index.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RoutedLoop {
    guides: [SprocketGrooves; 2],
    groove_index: u16,
    shaft_clearance_m: f64,
}

impl RoutedLoop {
    pub fn uses_connector(&self, id: &str) -> bool {
        self.guides
            .iter()
            .any(|guide| guide.grooves.iter().any(|groove| groove == id))
    }

    pub fn overlaps(&self, other: &Self) -> bool {
        if self.guides == other.guides {
            return self.groove_index == other.groove_index;
        }
        // Different reference pairs can describe the same seat with a different phase.
        self.guides.iter().any(|guide| {
            other
                .guides
                .iter()
                .any(|other| guide.grooves.iter().any(|id| other.grooves.contains(id)))
        })
    }

    fn pattern(&self, model: RubberBandModel) -> RubberBandNet {
        RubberBandNet {
            sprockets: self.guides.clone(),
            model,
            count: 1,
            shaft_clearance_m: self.shaft_clearance_m,
        }
    }

    pub fn geometry<'a>(
        &self,
        robot: &'a SimRobotSpec,
        model: RubberBandModel,
    ) -> Result<NetGeometry<'a>, crate::SimulationError> {
        self.pattern(model)
            .geometry_for_robot(robot, Some(self.groove_index))
    }

    pub fn validate_connectors(
        &self,
        connectors: &[CadConnector],
        model: RubberBandModel,
    ) -> Result<(), crate::SimulationError> {
        self.pattern(model)
            .geometry_at(connectors, Some(self.groove_index))?
            .validate_stretch(model)
    }
}

pub struct NetGeometry<'a> {
    pub body_id: &'a str,
    pub strips: Vec<ColliderSpec>,
    pub min_stretch: f64,
    pub max_stretch: f64,
}

impl RubberBandNet {
    pub fn geometry<'a>(
        &self,
        robot: &'a SimRobotSpec,
    ) -> Result<NetGeometry<'a>, crate::SimulationError> {
        self.geometry_for_robot(robot, None)
    }

    fn geometry_for_robot<'a>(
        &self,
        robot: &'a SimRobotSpec,
        groove: Option<u16>,
    ) -> Result<NetGeometry<'a>, crate::SimulationError> {
        let connectors = robot.cad.as_ref().map_or(&[][..], |cad| &cad.connectors);
        let geometry = self.geometry_at(connectors, groove)?;
        if !robot.bodies.iter().any(|body| body.id == geometry.body_id) {
            return Err(format!("Missing sprocket rotor {}.", geometry.body_id).into());
        }
        Ok(geometry)
    }

    pub fn geometry_from_connectors<'a>(
        &self,
        connectors: &'a [CadConnector],
    ) -> Result<NetGeometry<'a>, crate::SimulationError> {
        self.geometry_at(connectors, None)
    }

    pub fn generate_bands(
        &self,
        connectors: &[CadConnector],
    ) -> Result<Vec<RubberBand>, crate::SimulationError> {
        let geometry = self.geometry_from_connectors(connectors)?;
        self.validate_installation(&geometry)?;
        Ok(self
            .groove_indices()
            .map(|groove_index| {
                let mut band = RubberBand::from_spec(
                    self.sprockets
                        .each_ref()
                        .map(|guide| guide.grooves[0].clone()),
                    RubberBandSpec::new(self.model, 1, 1),
                );
                band.route = Some(RoutedLoop {
                    guides: self.sprockets.clone(),
                    groove_index,
                    shaft_clearance_m: self.shaft_clearance_m,
                });
                band
            })
            .collect())
    }

    fn groove_indices(&self) -> impl Iterator<Item = u16> {
        let pairs = u32::from(self.sprockets[0].teeth / 2);
        let count = u32::from(self.count);
        (0..count).map(move |i| ((i * pairs + count / 2) / count) as u16)
    }

    fn geometry_at<'a>(
        &self,
        connectors: &'a [CadConnector],
        groove: Option<u16>,
    ) -> Result<NetGeometry<'a>, crate::SimulationError> {
        let [a, b] = &self.sprockets;
        let pairs = a.teeth / 2;
        if a.teeth < 4 || !a.teeth.is_multiple_of(2) || a.teeth != b.teeth {
            return Err("Choose sprockets with the same even tooth count (at least four).".into());
        }
        if !(1..=pairs).contains(&self.count) {
            return Err(format!("Choose between 1 and {pairs} loops.").into());
        }
        if groove.is_some_and(|index| index >= pairs) {
            return Err("The band groove is outside the guide range.".into());
        }
        let lookup = |id: &str| {
            connectors
                .iter()
                .find(|c| c.id == id && Vector::from(c.position_body_m).is_finite())
                .ok_or_else(|| format!("Missing sprocket groove {id}."))
        };
        let [a0, a1, b0, b1] = [
            lookup(&a.grooves[0])?,
            lookup(&a.grooves[1])?,
            lookup(&b.grooves[0])?,
            lookup(&b.grooves[1])?,
        ];
        if a0.owner != a1.owner || b0.owner != b1.owner || a0.owner == b0.owner {
            return Err("Choose a groove pair from each of two different sprockets.".into());
        }
        if [a1, b0, b1].iter().any(|c| c.body_id != a0.body_id) {
            return Err("Fasten both sprockets to the same rigid rotor in CAD.".into());
        }
        let [a0_pos, a1_pos, b0_pos, b1_pos] =
            [a0, a1, b0, b1].map(|c| Vector::from(c.position_body_m));
        let centers = [(a0_pos + a1_pos) * 0.5, (b0_pos + b1_pos) * 0.5];
        let radial = [(a0_pos - a1_pos) * 0.5, (b0_pos - b1_pos) * 0.5];
        let radii = radial.map(Vector::length);
        let offset = centers[1] - centers[0];
        let axis = offset.normalize_or_zero();
        if !offset.length().is_finite()
            || offset.length() <= CAD_TOLERANCE_M
            || radii
                .iter()
                .any(|&r| !r.is_finite() || r <= CAD_TOLERANCE_M)
            || (radii[0] - radii[1]).abs() > CAD_TOLERANCE_M
            || radial.iter().any(|r| r.dot(axis).abs() > CAD_TOLERANCE_M)
        {
            return Err(
                "Choose coaxial, equal-sized sprockets and diametrically opposite grooves.".into(),
            );
        }

        let [ra, rb] = radial.map(|r| r.reject_from_normalized(axis).normalize());
        let pitch = std::f64::consts::TAU / f64::from(a.teeth);
        let phase = libm::atan2(axis.dot(ra.cross(rb)), ra.dot(rb));
        if (Rotation::from_axis_angle(axis, (phase / pitch).round() * pitch) * ra - rb).length()
            * radii[1]
            > CAD_TOLERANCE_M
        {
            return Err("The sprocket grooves must line up along the axle.".into());
        }

        let entry = self.model.entry();
        let clearance = self.shaft_clearance_m + entry.width_m * 0.5;
        if !self.shaft_clearance_m.is_finite()
            || self.shaft_clearance_m < 0.0
            || 2.0 * clearance >= radii[0].min(radii[1])
        {
            return Err("Choose a shaft clearance that fits inside the groove radius.".into());
        }
        let mut geometry = NetGeometry {
            body_id: &a0.body_id,
            strips: Vec::with_capacity(usize::from(self.count) * 8),
            min_stretch: f64::INFINITY,
            max_stretch: 0.0,
        };
        let indices = self.groove_indices().map(|index| groove.unwrap_or(index));
        for index in indices {
            let r = Rotation::from_axis_angle(axis, f64::from(index) * pitch) * ra;
            let t = axis.cross(r);
            let [left, right] = centers;
            let [l, h] = radii;
            let c = clearance;
            // Return across the outside faces and skirt the protruding shaft.
            let path = [
                left + r * l,
                right + r * h,
                right + (r + t) * c,
                right + (t - r) * c,
                right - r * h,
                left - r * l,
                left + (t - r) * c,
                left + (r + t) * c,
            ];
            let mut length = 0.0;
            for n in 0..path.len() {
                let (p, q) = (path[n], path[(n + 1) % path.len()]);
                let outward = match n {
                    0 => r,
                    4 => -r,
                    1..=3 => axis,
                    _ => -axis,
                };
                let thickness = entry.thickness_m;
                let x = (q - p).normalize();
                let y = outward.cross(x).normalize();
                let z = x.cross(y);
                let span = p.distance(q);
                length += span;
                geometry.strips.push(ColliderSpec {
                    local_pos_m: ((p + q) * 0.5 + z * (thickness * 0.5)).into(),
                    local_quat_xyzw: Rotation::from_mat3(
                        &rapier3d_f64::prelude::Matrix::from_cols(x, y, z),
                    )
                    .to_array(),
                    shape: ColliderShape::Box {
                        half_extents_m: [
                            (span + thickness) * 0.5,
                            entry.width_m * 0.5,
                            thickness * 0.5,
                        ],
                    },
                    material: Some(crate::engineering::surfaces::BANDS),
                    restitution: bands::NET_RESTITUTION,
                    is_sensor: false,
                    surface: ColliderSurface::Standard,
                    occurrence: Vec::new(),
                    optically_clear: false,
                });
            }
            let stretch = length / (2.0 * entry.flat_length_m);
            geometry.min_stretch = geometry.min_stretch.min(stretch);
            geometry.max_stretch = geometry.max_stretch.max(stretch);
        }
        Ok(geometry)
    }

    pub fn validate_installation(
        &self,
        geometry: &NetGeometry<'_>,
    ) -> Result<(), crate::SimulationError> {
        geometry.validate_stretch(self.model)
    }
}

impl NetGeometry<'_> {
    pub(crate) fn validate_stretch(
        &self,
        model: RubberBandModel,
    ) -> Result<(), crate::SimulationError> {
        if self.min_stretch <= 1.0 {
            return Err("This band is slack around the sprockets. Choose a shorter band.".into());
        }
        if self.max_stretch > model.entry().max_working_stretch {
            return Err(
                "This band exceeds its catalog working stretch. Choose a longer band.".into(),
            );
        }
        Ok(())
    }
}
