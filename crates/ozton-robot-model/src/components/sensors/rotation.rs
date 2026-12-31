//! Absolute magnetic encoder attached to a shaft. Velocity is observed between reports.
use serde::{Deserialize, Serialize};

use crate::{components::smart_port::Report, engineering::rotation_device};

pub const DEFAULT_PERIOD_MS: u32 = rotation_device::REPORT_PERIOD_MS as u32;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RotationSensor {
    /// Effective encoder resolution, distinct from the SDK reporting unit.
    pub counts_per_rev: u32,
    /// Total angular play between the driven shaft and magnet carrier.
    pub shaft_clearance_rad: f64,
}
impl Default for RotationSensor {
    fn default() -> Self {
        Self {
            counts_per_rev: rotation_device::COUNTS_PER_REV as u32,
            shaft_clearance_rad: 0.,
        }
    }
}
impl RotationSensor {
    fn quantize(self, rev: f64) -> f64 {
        let counts = f64::from(self.counts_per_rev);
        ((rev * counts).round() * (36_000. / counts)).round()
    }
}
#[derive(Debug)]
pub struct Encoder {
    revs_per_rad: f64,
    profile: RotationSensor,
    carrier_rev: f64,
    previous: f64,
    last_s: f64,
    filtered_velocity: f64,
    pub period_ms: u32,
}
impl Encoder {
    pub fn new(revs_per_rad: f64, initial: f64, profile: RotationSensor) -> Self {
        Self {
            revs_per_rad,
            profile,
            carrier_rev: initial * revs_per_rad,
            previous: profile.quantize(initial * revs_per_rad),
            last_s: 0.,
            filtered_velocity: 0.,
            period_ms: DEFAULT_PERIOD_MS,
        }
    }

    /// Read the magnet at the current shaft angle without disturbing the
    /// velocity interval between scheduled reports.
    pub fn position_cdeg(&mut self, angle: f64) -> f64 {
        let input = angle * self.revs_per_rad;
        let half = self.profile.shaft_clearance_rad / (2. * std::f64::consts::TAU);
        self.carrier_rev = self.carrier_rev.clamp(input - half, input + half);
        self.profile.quantize(self.carrier_rev)
    }

    pub fn measure(&mut self, angle: f64, time_s: f64) -> Report {
        let position = self.position_cdeg(angle);
        let elapsed = time_s - self.last_s;
        if elapsed > 0. {
            let raw = (position - self.previous) / elapsed;
            self.filtered_velocity += -(-elapsed / rotation_device::VELOCITY_FILTER_S).exp_m1()
                * (raw - self.filtered_velocity);
        }
        let velocity = self.filtered_velocity;
        self.last_s = time_s;
        self.previous = position;
        Report::Rotation { position, velocity }
    }
}

impl RotationSensor {
    pub(crate) fn valid(&self) -> bool {
        self.counts_per_rev > 0 && super::nonnegative(self.shaft_clearance_rad)
    }
    pub(crate) fn initial(port: u8, _heading: f64) -> super::state::RotationSensorState {
        super::state::RotationSensorState {
            port,
            timestamp_ms: 1,
            ..Default::default()
        }
    }
    pub(crate) fn install(
        self,
        mount: crate::components::sensors::Mount<'_>,
    ) -> Option<(crate::components::Sensor, u32)> {
        let crate::SensorKind::Rotation {
            joint_id,
            revs_per_rad,
        } = &mount.spec.kind
        else {
            return None;
        };
        let index = mount
            .joints
            .iter()
            .position(|joint| joint.id == *joint_id)?;
        let scale = if mount.spec.reversed {
            -*revs_per_rad
        } else {
            *revs_per_rad
        };
        Some((
            crate::components::Sensor::Rotation(
                index,
                Encoder::new(scale, mount.joints[index].position, self),
            ),
            DEFAULT_PERIOD_MS,
        ))
    }
}

#[test]
fn velocity_filter_uses_elapsed_time_without_delaying_position() {
    let mut encoder = Encoder::new(1., 0., RotationSensor::default());
    let Report::Rotation { position, velocity } = encoder.measure(0.25, 0.02) else {
        unreachable!()
    };
    assert_eq!(position, 9000.);
    assert!((velocity - 450000. * (1. - (-1_f64).exp())).abs() < 1e-6);
    let Report::Rotation { velocity: next, .. } = encoder.measure(0.25, 0.025) else {
        unreachable!()
    };
    assert!((next - velocity * (-0.25_f64).exp()).abs() < 1e-6);
}
