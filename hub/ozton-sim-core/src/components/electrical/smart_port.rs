//! The link delays reports, never the underlying sensor or the simulation clock.
use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::{
    SimRng,
    physics::{DistanceSensorState, SensorSnapshot},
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
pub(crate) enum Report {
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
pub(crate) struct Link {
    spec: SmartPort,
    rng: SimRng,
    pending: VecDeque<(u32, u32, Report)>,
}

impl SmartPort {
    pub(crate) fn connect(self, rng: SimRng) -> Link {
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
            let (_, timestamp, report) = self.pending.pop_front().unwrap();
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
