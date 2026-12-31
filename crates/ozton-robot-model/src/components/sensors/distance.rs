use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{SimRng, components::sensors::state::DistanceSensorState, engineering::v5_distance};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Distance {
    pub half_angle_rad: f64,
    pub min_incidence_cos: f64,
    pub bias_m: f64,
    pub noise_m: Option<f64>,
    /// Minimum diffuse return relative to a head-on target one metre away.
    pub min_return: f64,
}

impl Default for Distance {
    fn default() -> Self {
        Self {
            half_angle_rad: 0.,
            min_incidence_cos: 0.,
            bias_m: 0.,
            noise_m: None,
            // Estimate the detection floor from a head-on reference target at the
            // catalog range limit. Actual IR thresholds need a clear-panel bench test.
            min_return: 1. / Self::MAX_M.powi(2),
        }
    }
}

pub struct Echo {
    distance: f64,
    cosine: f64,
    piece: bool,
    signal: f64,
}

impl Distance {
    pub const MAX_M: f64 = v5_distance::MAX_M;

    pub fn echo(&self, distance: f64, incidence: f64, piece: bool, strength: f64) -> Option<Echo> {
        let cosine = incidence.abs().min(1.);
        let signal = strength * cosine / distance.powi(2);
        ((v5_distance::MIN_M..=Self::MAX_M).contains(&distance)
            && cosine >= self.min_incidence_cos
            && signal > 0.
            && signal >= self.min_return)
            .then_some(Echo {
                distance,
                cosine,
                piece,
                signal,
            })
    }

    pub fn measure(
        &self,
        port: u8,
        now: u32,
        orientation: Rotation,
        rng: &mut SimRng,
        noise: Option<f64>,
        mut cast: impl FnMut(Vector) -> Option<Echo>,
    ) -> DistanceSensorState {
        let mut out = DistanceSensorState {
            port,
            timestamp_ms: now,
            distance_mm: 9999,
            confidence: 0,
            object_size: -1,
            status: 0x82,
        };
        // Approximate the footprint with a center ray and eight equally spaced rim rays.
        let n = if self.half_angle_rad > 0. { 9 } else { 1 };
        let nearest = (0..n)
            .filter_map(|i| {
                let dir = if i == 0 {
                    Vector::Y
                } else {
                    let (s, c) = self.half_angle_rad.sin_cos();
                    let (y, x) = (f64::from(i) * std::f64::consts::FRAC_PI_4).sin_cos();
                    Vector::new(s * x, c, s * y)
                };
                cast(orientation * dir)
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance));
        if let Some(Echo {
            distance: mut d,
            cosine: cos,
            piece,
            signal,
        }) = nearest
        {
            if let Some(default) = noise {
                // Photon shot noise falls with the square root of the return.
                let sigma = self.noise_m.unwrap_or(default) / signal.sqrt();
                d += self.bias_m;
                if sigma > 0. {
                    d += sigma * rng.next_gaussian();
                }
            }
            if (v5_distance::MIN_M..=v5_distance::MAX_M).contains(&d) {
                let range = ((d - 0.5) / 1.5).clamp(0., 1.);
                out.distance_mm = (d * 1000.).round() as u32;
                out.confidence = (63. - 16. * range - 12. * (1. - cos))
                    .round()
                    .clamp(32., 63.) as u32;
                out.object_size = if piece { 75 } else { 140 };
                out.status = 0x86;
            }
        }
        out
    }
}

impl Distance {
    pub(crate) fn valid(&self) -> bool {
        self.bias_m.is_finite()
            && self.noise_m.is_none_or(super::nonnegative)
            && (0.0..std::f64::consts::FRAC_PI_2).contains(&self.half_angle_rad)
            && (0.0..=1.).contains(&self.min_incidence_cos)
            && super::nonnegative(self.min_return)
    }
    pub(crate) fn initial(port: u8, _heading: f64) -> super::state::DistanceSensorState {
        super::state::DistanceSensorState {
            port,
            distance_mm: 9999,
            object_size: -1,
            status: 0x82,
            timestamp_ms: 1,
            ..Default::default()
        }
    }
    pub(crate) fn apply_fit(
        robot: &mut crate::SimRobotSpec,
        calibration: &ozton_robot::calibration::Calibration,
    ) {
        for sensor in &robot.sensors {
            if sensor.kind == crate::SensorKind::Distance
                && let Some(measurement) = calibration.ranges.get(&sensor.port)
            {
                robot
                    .components
                    .distances
                    .entry(sensor.id.clone())
                    .or_default()
                    .noise_m = Some(measurement.sigma_m / measurement.reference_m);
            }
        }
    }
    pub(crate) fn install(
        self,
        mount: crate::components::sensors::Mount<'_>,
    ) -> Option<(crate::components::Sensor, u32)> {
        let next = *mount.stagger;
        *mount.stagger += 8;
        Some((crate::components::Sensor::Distance(self, mount.rng), next))
    }
}

#[test]
fn clear_sheet_returns_are_weaker_and_transmission_counts_both_directions() {
    use crate::components::polycarbonate::{IR_REFLECTION, IR_TRANSMISSION};
    let sensor = Distance {
        min_return: 0.1,
        ..Default::default()
    };
    assert!((0.09..0.10).contains(&IR_REFLECTION));
    assert!(sensor.echo(0.5, 1., false, IR_REFLECTION).is_some());
    assert!(sensor.echo(1., 1., false, IR_REFLECTION).is_none());
    let echo = sensor
        .echo(1.5, 1., false, IR_TRANSMISSION.powi(2))
        .unwrap();
    assert!((echo.signal - 0.86_f64.powi(2) / 2.25).abs() < 1e-10);
}
