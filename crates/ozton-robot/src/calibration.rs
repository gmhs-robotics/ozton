//! Project calibration shared by Hub, the simulation loader and firmware codegen.
//! Values are absolute, so repeated imports never compound a correction.
use std::{collections::BTreeMap, path::Path};

use serde::{Deserialize, Serialize};

use crate::{DescriptionError, DeviceKind, MotorKind, Robot};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Calibration {
    /// Effective rolling diameter established against independent chassis motion.
    pub drive_diameter_m: Option<f64>,
    pub track_width_m: Option<f64>,
    pub battery_resistance_ohm: Option<f64>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub wheels: BTreeMap<String, WheelFit>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub smart_ports: BTreeMap<u8, LinkFit>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub joint_damping_nm_s_rad: BTreeMap<String, f64>,
    pub motors: BTreeMap<u8, Motor>,
    /// Stationary range repeatability, in metres, at the observed distance.
    pub ranges: BTreeMap<u8, RangeNoise>,
    pub gyro_sigma_rad_s: BTreeMap<u8, f64>,
    /// Signed wheel travel per radian of chassis rotation, in tracking order.
    pub wheel_lever_m: BTreeMap<u8, f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motor {
    pub gearset: MotorKind,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub velocity_response_s: Option<f64>,
    pub electrical: Option<Electrical>,
    pub feedforward: Option<Feedforward>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Electrical {
    pub emf_v_per_rpm: f64,
    pub resistance_ohm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feedforward {
    pub load_v: f64,
    pub ks_v: f64,
    pub kv_v_s_rad: f64,
    pub ka_v_s2_rad: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RangeNoise {
    pub sigma_m: f64,
    pub reference_m: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WheelFit {
    pub foam_grip_scale: Option<f64>,
    pub roller_resistance_coeff: Option<f64>,
    pub rolling_resistance_coeff: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkFit {
    pub kind: DeviceKind,
    pub latency_ms: Option<u32>,
    pub jitter_ms: Option<u32>,
    pub loss_probability: Option<f64>,
}

impl Calibration {
    /// Keep prior measurements when this route did not exercise a device.
    pub fn merge(&mut self, update: &Self) {
        self.drive_diameter_m = update.drive_diameter_m.or(self.drive_diameter_m);
        self.track_width_m = update.track_width_m.or(self.track_width_m);
        self.battery_resistance_ohm = update
            .battery_resistance_ohm
            .or(self.battery_resistance_ohm);
        self.ranges.extend(&update.ranges);
        for (id, fit) in &update.wheels {
            let prior = self.wheels.entry(id.clone()).or_default();
            prior.foam_grip_scale = fit.foam_grip_scale.or(prior.foam_grip_scale);
            prior.roller_resistance_coeff = fit
                .roller_resistance_coeff
                .or(prior.roller_resistance_coeff);
            prior.rolling_resistance_coeff = fit
                .rolling_resistance_coeff
                .or(prior.rolling_resistance_coeff);
        }
        for (&port, fit) in &update.smart_ports {
            let prior = self.smart_ports.entry(port).or_insert(*fit);
            if prior.kind != fit.kind {
                *prior = *fit;
            } else {
                prior.latency_ms = fit.latency_ms.or(prior.latency_ms);
                prior.jitter_ms = fit.jitter_ms.or(prior.jitter_ms);
                prior.loss_probability = fit.loss_probability.or(prior.loss_probability);
            }
        }
        self.joint_damping_nm_s_rad
            .extend(update.joint_damping_nm_s_rad.clone());
        self.gyro_sigma_rad_s.extend(&update.gyro_sigma_rad_s);
        self.wheel_lever_m.extend(&update.wheel_lever_m);
        for (&port, motor) in &update.motors {
            let mut next = *motor;
            if let Some(old) = self.motors.get(&port).filter(|m| m.gearset == next.gearset) {
                next.electrical = next.electrical.or(old.electrical);
                next.velocity_response_s = next.velocity_response_s.or(old.velocity_response_s);
                next.feedforward = next.feedforward.or(old.feedforward);
            }
            self.motors.insert(port, next);
        }
    }

    pub fn read(root: &Path) -> Result<Option<Self>, DescriptionError> {
        #[derive(Deserialize)]
        struct Project {
            calibration: Option<Calibration>,
        }
        let path = root.join("ozton.json");
        let bytes = match std::fs::read(&path) {
            Ok(bytes) => bytes,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(source) => return Err(DescriptionError::Io { path, source }),
        };
        let value = serde_json::from_slice::<Project>(&bytes)?.calibration;
        if let Some(profile) = &value {
            profile.validate()?;
        }
        Ok(value)
    }

    pub fn validate(&self) -> Result<(), DescriptionError> {
        let positive = |x: f64| x.is_finite() && x > 0.;
        let port = |p: &u8| (1..=21).contains(p);
        if self.drive_diameter_m.is_some_and(|v| !positive(v))
            || self.track_width_m.is_some_and(|v| !positive(v))
            || self.battery_resistance_ohm.is_some_and(|v| !positive(v))
            || self.wheels.iter().any(|(id, fit)| {
                id.trim().is_empty()
                    || [
                        fit.foam_grip_scale,
                        fit.roller_resistance_coeff,
                        fit.rolling_resistance_coeff,
                    ]
                    .into_iter()
                    .flatten()
                    .any(|v| !v.is_finite() || v < 0.)
            })
            || self.smart_ports.iter().any(|(p, fit)| {
                !port(p)
                    || fit
                        .loss_probability
                        .is_some_and(|v| !(0.0..=1.).contains(&v))
            })
            || self
                .joint_damping_nm_s_rad
                .iter()
                .any(|(id, value)| id.trim().is_empty() || !value.is_finite() || *value < 0.)
            || self.wheel_lever_m.values().any(|v| !v.is_finite())
            || self
                .ranges
                .iter()
                .any(|(p, r)| !port(p) || !positive(r.sigma_m) || !positive(r.reference_m))
            || self
                .gyro_sigma_rad_s
                .iter()
                .any(|(p, v)| !port(p) || !positive(*v))
            || self.motors.iter().any(|(p, m)| {
                !port(p)
                    || m.velocity_response_s.is_some_and(|v| !positive(v))
                    || m.electrical
                        .is_some_and(|e| !positive(e.emf_v_per_rpm) || !positive(e.resistance_ohm))
                    || m.feedforward.is_some_and(|f| {
                        !f.load_v.is_finite()
                            || !f.ks_v.is_finite()
                            || f.ks_v < 0.
                            || !positive(f.kv_v_s_rad)
                            || !positive(f.ka_v_s2_rad)
                    })
            })
        {
            return Err(DescriptionError::Validation(
                "Invalid calibration values or Smart Ports".into(),
            ));
        }
        Ok(())
    }

    pub fn check_hardware(&self, robot: &Robot) -> Result<(), DescriptionError> {
        self.validate()?;
        let check = |port, kind, gear| {
            if robot
                .devices
                .values()
                .any(|d| d.port == port && d.kind == kind && d.gearset == gear)
            {
                Ok(())
            } else {
                Err(DescriptionError::Validation(format!(
                    "Calibration no longer matches port {port}. Clear or refit the project calibration."
                )))
            }
        };
        for (&port, fit) in &self.smart_ports {
            if !robot
                .devices
                .values()
                .any(|device| device.port == port && device.kind == fit.kind)
            {
                return Err(DescriptionError::Validation(format!(
                    "Smart Port {port} changed device type. Clear or refit calibration."
                )));
            }
        }
        for (&port, m) in &self.motors {
            check(port, DeviceKind::Motor, Some(m.gearset))?;
        }
        for &port in self.ranges.keys() {
            check(port, DeviceKind::Distance, None)?;
        }
        for &port in self.gyro_sigma_rad_s.keys() {
            check(port, DeviceKind::Inertial, None)?;
        }
        Ok(())
    }
}
