//! Measurements are attached to stable part IDs and survive Smart Port rewiring.
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use super::{distance::Distance, gear::Gear, imu::Imu, smart_port::SmartPort};
use crate::{SensorKind, spec::SimRobotSpec};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ComponentProfiles {
    /// Paired CAD occurrences with intentional interference (e.g. a through-bolt
    /// and a perforated plate represented by a box).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub mounting_fits: Vec<[Vec<String>; 2]>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub start_joints_rad: BTreeMap<String, f64>,
    /// Installed viscous damping by CAD revolute mate, in N·m·s/rad.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub joint_damping_nm_s_rad: BTreeMap<String, f64>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub start_slides_m: BTreeMap<String, f64>,
    /// Gravity-settled root links without a guide or hinge, in the chassis frame.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub start_free_bodies: BTreeMap<String, FreeBodyPose>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub finishes: Vec<(Vec<String>, String)>,
    pub motors: BTreeMap<String, crate::motor::MotorProfile>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub flex_wheels: BTreeMap<String, super::wheel::FlexWheel>,
    pub wheels: BTreeMap<String, super::wheel::Wheel>,
    /// Legacy contact list. All independent bodies now participate automatically.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub self_contacts: Vec<[String; 2]>,
    pub imus: BTreeMap<String, Imu>,
    pub rotations: BTreeMap<String, super::rotation::RotationSensor>,
    pub distances: BTreeMap<String, Distance>,
    pub smart_ports: BTreeMap<String, SmartPort>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub cables: BTreeMap<String, super::mechanical::cable::Cable>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub slides: BTreeMap<String, super::mechanical::cable::LinearSlide>,
    pub springs: BTreeMap<String, super::spring::Spring>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub rubber_bands: BTreeMap<String, super::mechanical::rubber_band::RubberBand>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub rubber_band_nets: BTreeMap<String, super::mechanical::rubber_band::net::RubberBandNet>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub polycarbonates: BTreeMap<String, super::polycarbonate::Polycarbonate>,
    pub chains: BTreeMap<String, super::mechanical::chain::Chain>,
    pub gears: BTreeMap<String, Gear>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FreeBodyPose {
    pub position_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

impl ComponentProfiles {
    pub fn is_empty(&self) -> bool {
        self == &Self::default()
    }

    pub(crate) fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        robot.starting_poses()?;
        for (id, damping) in &self.joint_damping_nm_s_rad {
            if !damping.is_finite() || *damping < 0. || !robot.joints.iter().any(|j| j.id == *id) {
                return Err(format!("invalid damping or unknown joint {id}").into());
            }
        }
        for (id, cable) in &self.cables {
            cable
                .validate(robot)
                .map_err(|e| format!("cable {id}: {e}"))?;
        }
        for (id, slide) in &self.slides {
            slide
                .validate(robot)
                .map_err(|e| format!("slide {id}: {e}"))?;
        }
        for (id, band) in &self.rubber_bands {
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
        for (id, net) in &self.rubber_band_nets {
            net.geometry(robot)
                .and_then(|geometry| net.validate_installation(&geometry))
                .map_err(|error| format!("rubber band net {id}: {error}"))?;
        }
        super::polycarbonate::Polycarbonate::validate_all(&self.polycarbonates, robot)?;
        for (id, spring) in &self.springs {
            if !spring.valid() || !robot.joints.iter().any(|j| j.id == *id) {
                return Err(format!("invalid spring or unknown hinge {id}").into());
            }
        }
        for (id, chain) in &self.chains {
            let bound=robot.connections.iter().any(|c| {
                c.id == *id && matches!(c.kind, crate::ConnectionKind::Chain { slack_rad, .. } if slack_rad == chain.slack_rad)
            });
            if !bound {
                return Err(format!("unbound chain {id}").into());
            }
        }
        Gear::validate_all(&self.gears, robot)?;
        for (id, profile) in &self.motors {
            if !robot.motors.iter().any(|m| m.id == *id) || !profile.valid() {
                return Err(format!("invalid motor profile {id}").into());
            }
        }
        for (id, flex) in &self.flex_wheels {
            flex.validate(id, robot)?;
        }
        for (id, wheel) in &self.wheels {
            let mut surfaces = robot
                .bodies
                .iter()
                .filter(|b| b.id == *id)
                .flat_map(|b| &b.colliders)
                .filter_map(|c| match c.surface {
                    crate::ColliderSurface::AnisotropicWheel { kind, radius_m, .. } => {
                        Some((kind, radius_m))
                    }
                    _ => None,
                })
                .peekable();
            if surfaces.peek().is_none()
                || !surfaces.all(|(kind, radius)| wheel.valid(kind, radius))
            {
                return Err(format!("invalid wheel profile {id}").into());
            }
        }
        super::mechanical::contact::validate(&self.self_contacts, robot)?;
        let sensor = |id: &str| robot.sensors.iter().find(|s| s.id == id).map(|s| &s.kind);
        let valid_noise = |n: f64| n.is_finite() && n >= 0.;
        let valid_scale = |value: f64| value.is_finite() && value > -1.;
        if !valid_noise(robot.physics.tire_grip_scale)
            || !valid_noise(robot.physics.omni_lateral_scale)
        {
            return Err("invalid wheel friction scale".into());
        }
        if !valid_scale(robot.physics.imu_scale_error)
            || !valid_noise(robot.physics.imu_gyro_noise_dps)
            || !valid_noise(robot.physics.distance_noise_m)
        {
            return Err("invalid sensor scale or noise".into());
        }
        for (id, i) in &self.imus {
            if !matches!(sensor(id), Some(SensorKind::Imu))
                || !i.bias_dps.is_finite()
                || !i.scale_error.is_none_or(valid_scale)
                || i.calibration_ms == Some(0)
                || !i.noise_dps.is_none_or(valid_noise)
            {
                return Err(format!("invalid IMU profile {id}").into());
            }
        }
        for (id, r) in &self.rotations {
            if !matches!(sensor(id), Some(SensorKind::Rotation { .. }))
                || r.counts_per_rev == 0
                || !valid_noise(r.shaft_clearance_rad)
            {
                return Err(format!("invalid rotation sensor profile {id}").into());
            }
        }
        for (id, d) in &self.distances {
            if !matches!(sensor(id), Some(SensorKind::Distance))
                || !d.bias_m.is_finite()
                || !d.noise_m.is_none_or(valid_noise)
                || !(0.0..std::f64::consts::FRAC_PI_2).contains(&d.half_angle_rad)
                || !(0.0..=1.).contains(&d.min_incidence_cos)
                || !valid_noise(d.min_return)
            {
                return Err(format!("invalid distance profile {id}").into());
            }
        }
        for (id, p) in &self.smart_ports {
            if (!robot.motors.iter().any(|m| m.id == *id)
                && matches!(sensor(id), None | Some(SensorKind::Radio)))
                || !(0.0..=1.).contains(&p.loss_probability)
            {
                return Err(format!("invalid Smart Port profile {id}").into());
            }
        }
        Ok(())
    }
}
