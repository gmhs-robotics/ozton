//! Gyroscope integration and stationary zero-rate calibration in the sensor frame.
use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{SimRng, components::smart_port::Report, engineering::imu_device};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Imu {
    /// Stationary zero-rate output before calibration.
    pub bias_dps: f64,
    /// RMS noise at the report rate.
    pub noise_dps: Option<f64>,
    /// Override the simulator's accelerated calibration interval.
    pub calibration_ms: Option<u32>,
}

#[derive(Debug, Default)]
pub(crate) struct Integration {
    elapsed: f64,
    accel_elapsed: f64,
    angle: Vector,
    previous_velocity: Vector,
    correction: f64,
    calibration_s: f64,
    calibration_angle: f64,
    remaining_s: f64,
}

#[derive(Debug)]
pub(crate) struct InertialUnit {
    pub spec: Imu,
    pub rng: SimRng,
    pub heading: f64,
    pub integration: Integration,
}

impl InertialUnit {
    pub fn calibrate(&mut self) -> u32 {
        let ms = self
            .spec
            .calibration_ms
            .unwrap_or(imu_device::CALIBRATION_MS as u32);
        let state = &mut self.integration;
        state.calibration_angle = 0.;
        state.calibration_s = 0.;
        state.remaining_s = f64::from(ms) * 0.001;
        ms
    }
    pub fn zero(&mut self, heading: f64) {
        self.heading = heading;
        self.integration.angle = Vector::ZERO;
        self.integration.elapsed = 0.;
    }
    pub fn observe(&mut self, local_gyro: Vector, dt: f64) {
        self.integration.angle += local_gyro * dt;
        self.integration.elapsed += dt;
        self.integration.accel_elapsed += dt;
    }
    pub fn sample(
        &mut self,
        attitude: Rotation,
        velocity: Vector,
        gravity: f64,
        noise: Option<f64>,
    ) -> Report {
        let state = &mut self.integration;
        let dt = state.elapsed;
        let mut dps = (state.angle / dt).to_array().map(f64::to_degrees);
        state.angle = Vector::ZERO;
        state.elapsed = 0.;
        if let Some(default) = noise {
            dps[2] += self.spec.bias_dps;
            let sigma = self.spec.noise_dps.unwrap_or(default);
            if sigma > 0. {
                for v in &mut dps {
                    *v += self.rng.next_gaussian() * sigma;
                }
            }
        }
        // Movement during the reference interval becomes part of the estimated bias.
        let calibration = dt.min(state.remaining_s);
        if calibration > 0. {
            state.calibration_angle += dps[2] * calibration;
            state.calibration_s += calibration;
            state.remaining_s -= calibration;
            state.correction = state.calibration_angle / state.calibration_s;
        }
        dps[2] -= state.correction;
        self.heading += dps[2].to_radians() * (dt - calibration);
        let accel = (velocity - state.previous_velocity) / state.accel_elapsed;
        state.accel_elapsed = 0.;
        state.previous_velocity = velocity;
        let (_, pitch, roll) = crate::physics::world::quat_to_ypr(attitude);
        Report::Imu {
            heading: self.heading,
            pitch,
            roll,
            gyro: dps,
            accel: (attitude.inverse() * (accel / gravity + Vector::Z)).to_array(),
        }
    }
}

#[test]
fn movement_during_calibration_changes_the_zero_rate() {
    for speed in [0., 1.] {
        let mut imu = InertialUnit {
            spec: Imu {
                bias_dps: 2.,
                ..Default::default()
            },
            rng: SimRng::new(42),
            heading: 0.,
            integration: Default::default(),
        };
        imu.calibrate();
        imu.observe(Vector::Z * speed, 0.060);
        imu.sample(Rotation::IDENTITY, Vector::ZERO, 9.81, Some(0.));
        imu.observe(Vector::ZERO, 0.010);
        imu.sample(Rotation::IDENTITY, Vector::ZERO, 9.81, Some(0.));
        assert!((imu.heading + 0.010 * speed).abs() < 1e-10);
    }
}
