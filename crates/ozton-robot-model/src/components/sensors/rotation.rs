//! Absolute magnetic encoder attached to a shaft. Velocity is observed between reports.
use serde::{Deserialize, Serialize};

use crate::{components::smart_port::Report, engineering::rotation_device};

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
}
impl Encoder {
    pub fn new(revs_per_rad: f64, initial: f64, profile: RotationSensor) -> Self {
        Self {
            revs_per_rad,
            profile,
            carrier_rev: initial * revs_per_rad,
            previous: profile.quantize(initial * revs_per_rad),
            last_s: 0.,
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
        let velocity = (position - self.previous) / (time_s - self.last_s);
        self.last_s = time_s;
        self.previous = position;
        Report::Rotation { position, velocity }
    }
}
