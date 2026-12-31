//! Gyroscope integration and stationary zero-rate calibration in the sensor frame.
use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{SimRng, components::smart_port::Report, engineering::imu_device};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Imu {
    /// Stationary zero-rate output before calibration.
    pub bias_dps: f64,
    /// Fractional gyro sensitivity error. Stationary calibration only estimates bias.
    pub scale_error: Option<f64>,
    /// RMS noise at the report rate.
    pub noise_dps: Option<f64>,
    /// Measured calibration duration for this device, overriding the catalog.
    pub calibration_ms: Option<u32>,
}

#[derive(Debug, Default)]
struct Integration {
    elapsed: f64,
    accel_elapsed: f64,
    angle: Vector,
    previous_velocity: Vector,
    correction: f64,
    calibration_s: f64,
    calibration_degrees: f64,
    report_calibration_rad: f64,
    remaining_s: f64,
}

#[derive(Debug)]
pub struct InertialUnit {
    pub spec: Imu,
    pub rng: SimRng,
    pub heading: f64,
    integration: Integration,
}

impl InertialUnit {
    pub fn new(spec: Imu, heading: f64, rng: SimRng) -> Self {
        Self {
            spec,
            heading,
            rng,
            integration: Integration::default(),
        }
    }

    pub fn calibrate(&mut self) -> u32 {
        let ms = self
            .spec
            .calibration_ms
            .unwrap_or(imu_device::CALIBRATION_MS as u32);
        let state = &mut self.integration;
        state.calibration_degrees = 0.;
        state.report_calibration_rad = 0.;
        state.calibration_s = 0.;
        state.remaining_s = f64::from(ms) * 0.001;
        ms
    }
    pub fn zero(&mut self, heading: f64) {
        self.heading = heading;
        self.integration.angle = Vector::ZERO;
        self.integration.report_calibration_rad = 0.;
        self.integration.elapsed = 0.;
    }
    pub fn observe(&mut self, local_gyro: Vector, dt: f64) {
        let local_gyro = local_gyro * (1. + self.spec.scale_error.unwrap_or_default());
        let state = &mut self.integration;
        // Calibration can end between Smart Port reports. A turn after the
        // ready signal must not enter the zero-rate estimate for that report.
        let calibrating = (state.remaining_s - state.elapsed).clamp(0., dt);
        state.report_calibration_rad += local_gyro.z * calibrating;
        state.angle += local_gyro * dt;
        state.elapsed += dt;
        state.accel_elapsed += dt;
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
        let physical_rate = dps[2];
        let turn = state.angle.z - state.report_calibration_rad;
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
        let sensor_error = dps[2] - physical_rate;
        let calibration = dt.min(state.remaining_s);
        if calibration > 0. {
            state.calibration_degrees +=
                state.report_calibration_rad.to_degrees() + sensor_error * calibration;
            state.calibration_s += calibration;
            state.remaining_s -= calibration;
            state.correction = state.calibration_degrees / state.calibration_s;
        }
        state.report_calibration_rad = 0.;
        dps[2] -= state.correction;
        self.heading += turn + (sensor_error - state.correction).to_radians() * (dt - calibration);
        let accel = (velocity - state.previous_velocity) / state.accel_elapsed;
        state.accel_elapsed = 0.;
        state.previous_velocity = velocity;
        let (_, pitch, roll) = ozton_rigid_body::quat_to_ypr(attitude);
        Report::Imu {
            heading: self.heading,
            pitch,
            roll,
            gyro: dps,
            accel: (attitude.inverse() * (accel / gravity + Vector::Z)).to_array(),
        }
    }
}

impl Imu {
    pub(crate) fn valid(&self) -> bool {
        self.bias_dps.is_finite()
            && self
                .scale_error
                .is_none_or(|value| value.is_finite() && value > -1.)
            && self.calibration_ms != Some(0)
            && self.noise_dps.is_none_or(super::nonnegative)
    }
    pub(crate) fn initial(port: u8, heading: f64) -> super::state::ImuSensorState {
        super::state::ImuSensorState {
            port,
            heading_zero_rad: heading,
            sampled_heading_rad: heading,
            ready_timestamp_ms: 1,
            accel_g: [0., 0., 1.],
            ..Default::default()
        }
    }
    pub(crate) fn apply_fit(
        robot: &mut crate::SimRobotSpec,
        calibration: &ozton_robot::calibration::Calibration,
    ) {
        for sensor in &robot.sensors {
            if sensor.kind == crate::SensorKind::Imu
                && let Some(measurement) = calibration.gyro_sigma_rad_s.get(&sensor.port)
            {
                robot
                    .components
                    .imus
                    .entry(sensor.id.clone())
                    .or_default()
                    .noise_dps = Some(measurement.to_degrees());
            }
        }
    }
    pub(crate) fn perturb(
        robot: &mut crate::SimRobotSpec,
        sample: crate::components::Perturbation,
    ) {
        for sensor in &robot.sensors {
            if sensor.kind == crate::SensorKind::Imu {
                let imu = robot.components.imus.entry(sensor.id.clone()).or_default();
                let baseline = imu.scale_error.unwrap_or_default();
                // Compose gains so even a slow gyro preserves its polarity.
                imu.scale_error = Some((1. + baseline).mul_add(sample.imu_scale_error, baseline));
            }
        }
    }
    pub(crate) fn install(
        self,
        mount: crate::components::sensors::Mount<'_>,
    ) -> Option<(crate::components::Sensor, u32)> {
        Some((
            crate::components::Sensor::Imu(
                InertialUnit::new(self, mount.heading, mount.rng),
                Rotation::IDENTITY,
            ),
            10,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn report(imu: &mut InertialUnit) {
        imu.sample(Rotation::IDENTITY, Vector::ZERO, 9.81, Some(0.));
    }

    #[test]
    fn stationary_calibration_removes_bias_and_preserves_sensitivity_error() {
        let mut imu = InertialUnit::new(
            Imu {
                scale_error: Some(0.02),
                bias_dps: 3.,
                ..Default::default()
            },
            0.,
            SimRng::new(1),
        );
        imu.calibrate();
        imu.observe(Vector::ZERO, 2.);
        report(&mut imu);
        imu.observe(Vector::Z, 1.);
        let Report::Imu { heading, gyro, .. } =
            imu.sample(Rotation::IDENTITY, Vector::ZERO, 9.81, Some(0.))
        else {
            unreachable!()
        };
        assert!((heading - 1.02).abs() < 1e-10);
        assert!((gyro[2].to_radians() - 1.02).abs() < 1e-10);
    }

    #[test]
    fn brief_startup_motion_is_averaged_over_the_device_interval() {
        let mut imu = InertialUnit::new(Imu::default(), 0., SimRng::new(1));
        assert_eq!(imu.calibrate(), 2000);
        for tick in 0..200 {
            imu.observe(if tick == 0 { Vector::Z } else { Vector::ZERO }, 0.01);
            report(&mut imu);
        }
        assert!(imu.heading.abs() < 1e-10);
        imu.observe(Vector::ZERO, 1.);
        report(&mut imu);
        assert!((imu.heading + 0.005).abs() < 1e-10);
    }

    #[test]
    fn a_turn_after_calibration_in_the_same_report_is_measured_in_full() {
        let spec = Imu {
            calibration_ms: Some(16),
            bias_dps: 2.,
            ..Imu::default()
        };
        let mut imu = InertialUnit::new(spec, 1.2, SimRng::new(1));
        assert_eq!(imu.calibrate(), 16);
        imu.observe(Vector::ZERO, 0.010);
        report(&mut imu);
        imu.observe(Vector::ZERO, 0.006);
        imu.observe(Vector::Z, 0.004);
        report(&mut imu);
        imu.observe(Vector::ZERO, 0.5);
        report(&mut imu);
        assert!((imu.heading - 1.204).abs() < 1e-10);
    }
}
