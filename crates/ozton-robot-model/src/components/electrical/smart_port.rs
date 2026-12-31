//! The link delays reports, never the underlying sensor or the simulation clock.
use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::{
    SimRng,
    components::sensors::state::{DistanceSensorState, SensorSnapshot},
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SmartPort {
    pub latency_ms: u32,
    /// Additional uniformly distributed latency, inclusive.
    pub jitter_ms: u32,
    pub loss_probability: f64,
}

#[derive(Clone, Copy, Debug)]
pub enum Report {
    Motor(crate::motor::encoder::EncoderSample),
    Imu {
        heading: f64,
        pitch: f64,
        roll: f64,
        gyro: [f64; 3],
        accel: [f64; 3],
    },
    Rotation {
        position: f64,
        velocity: f64,
    },
    Distance(DistanceSensorState),
}

#[derive(Debug)]
pub struct Link {
    spec: SmartPort,
    rng: SimRng,
    pending: VecDeque<(u32, u32, Report)>,
}

impl SmartPort {
    pub fn connect(self, rng: SimRng) -> Link {
        Link {
            spec: self,
            rng,
            pending: VecDeque::new(),
        }
    }
}
impl Link {
    pub fn send(&mut self, now: u32, value: Report) {
        if self.spec.loss_probability > 0. && self.rng.next_f64() < self.spec.loss_probability {
            return;
        }
        let jitter = if self.spec.jitter_ms == 0 {
            0
        } else {
            (self.rng.next_u64() % (u64::from(self.spec.jitter_ms) + 1)) as u32
        };
        self.pending.push_back((
            now.saturating_add(self.spec.latency_ms)
                .saturating_add(jitter),
            now,
            value,
        ));
    }
    pub fn deliver(&mut self, now: u32, port: u8, out: &mut SensorSnapshot) {
        while self.pending.front().is_some_and(|v| v.0 <= now) {
            let Some((_, timestamp, report)) = self.pending.pop_front() else {
                break;
            };
            match report {
                Report::Motor(s) => {
                    out.encoders.insert(port, s);
                }
                Report::Imu {
                    heading,
                    pitch,
                    roll,
                    gyro,
                    accel,
                } => {
                    if let Some(imu) = out.imus.get_mut(&port) {
                        imu.sampled_heading_rad = heading;
                        imu.gyro_dps = gyro;
                        imu.pitch_rad = pitch;
                        imu.roll_rad = roll;
                        imu.accel_g = accel;
                        imu.ready_timestamp_ms = timestamp;
                    }
                }
                Report::Distance(d) => {
                    out.distances.insert(port, d);
                }
                Report::Rotation { position, velocity } => {
                    if let Some(r) = out.rotations.get_mut(&port) {
                        let sign = if r.reverse { -1. } else { 1. };
                        r.position_cdeg = (sign * position + r.offset_cdeg).round() as i32;
                        r.velocity_cdeg_s = (sign * velocity).round() as i32;
                        r.timestamp_ms = timestamp;
                    }
                }
            }
        }
    }
    pub fn flush(&mut self) {
        self.pending.clear();
    }
}

impl SmartPort {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, p) in profiles {
            if (!robot.motors.iter().any(|m| m.id == *id)
                && matches!(
                    robot
                        .sensors
                        .iter()
                        .find(|device| device.id == *id)
                        .map(|device| &device.kind),
                    None | Some(crate::SensorKind::Radio)
                ))
                || !(0.0..=1.).contains(&p.loss_probability)
            {
                return Err(format!("invalid Smart Port profile {id}").into());
            }
        }
        Ok(())
    }
    pub(crate) fn apply_fit(
        robot: &mut crate::SimRobotSpec,
        calibration: &ozton_robot::calibration::Calibration,
    ) {
        for (port, id) in robot
            .motors
            .iter()
            .map(|m| (m.port, &m.id))
            .chain(robot.sensors.iter().map(|s| (s.port, &s.id)))
        {
            if let Some(fit) = calibration.smart_ports.get(&port) {
                let link = robot.components.smart_ports.entry(id.clone()).or_default();
                link.latency_ms = fit.latency_ms.unwrap_or(link.latency_ms);
                link.jitter_ms = fit.jitter_ms.unwrap_or(link.jitter_ms);
                link.loss_probability = fit.loss_probability.unwrap_or(link.loss_probability);
            }
        }
    }
}
