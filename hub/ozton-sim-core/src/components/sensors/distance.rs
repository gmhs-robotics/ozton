use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{SimRng, engineering::v5_distance, physics::DistanceSensorState};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Distance {
    pub half_angle_rad: f64,
    pub min_incidence_cos: f64,
    pub bias_m: f64,
    pub noise_m: Option<f64>,
    /// Minimum diffuse return relative to a head-on target one metre away.
    pub min_return: f64,
}

impl Distance {
    pub(crate) fn measure(
        &self,
        port: u8,
        now: u32,
        orientation: Rotation,
        rng: &mut SimRng,
        noise: Option<f64>,
        mut cast: impl FnMut(Vector) -> Option<(f64, Vector, bool)>,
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
                let dir = orientation * dir;
                let (distance, normal, piece) = cast(dir)?;
                let cos = dir.dot(normal).abs().min(1.);
                let signal = cos / distance.powi(2);
                ((v5_distance::MIN_M..=v5_distance::MAX_M).contains(&distance)
                    && cos >= self.min_incidence_cos
                    && signal > 0.
                    && signal > 0.
                    && signal >= self.min_return)
                    .then_some((distance, cos, piece, signal))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((mut d, cos, piece, signal)) = nearest {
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

#[test]
fn distant_and_oblique_returns_can_fall_below_threshold() {
    let sensor = Distance {
        min_return: 0.5,
        ..Default::default()
    };
    let read = |range, normal| {
        sensor
            .measure(
                1,
                10,
                Rotation::IDENTITY,
                &mut SimRng::new(42),
                None,
                |_| Some((range, normal, false)),
            )
            .distance_mm
    };
    assert_eq!(read(1., -Vector::Y), 1000);
    assert_eq!(read(2., -Vector::Y), 9999);
    assert_eq!(read(1., Vector::new(0.96, -0.28, 0.)), 9999);
}
