//! Typed, allocation-free values embedded by the project hardware macro.
use std::time::Duration;

use crate::{
    control::{MotorFeedforward, Pid},
    localization::VelocityConfig,
    qty,
    tracking::range::DistanceTracker,
    uom::si::f64::Length,
};

/// Reviewed model coefficients. The application chooses which loops use them.
#[derive(Clone, Copy, Default)]
pub struct Calibration {
    pub drive_diameter_m: Option<f64>,
    pub track_width_m: Option<f64>,
    pub motor_models: &'static [(u8, MotorModel)],
    pub range_sigma_m: &'static [(u8, f64)],
    pub gyro_sigma_rad_s: &'static [(u8, f64)],
    pub wheel_lever_m: &'static [(u8, f64)],
}

#[derive(Clone, Copy)]
pub struct MotorModel {
    /// Constant load identified separately from direction-dependent friction.
    pub load_v: f64,
    pub ks_v: f64,
    pub kv_v_s_rad: f64,
    pub ka_v_s2_rad: f64,
}

impl MotorModel {
    pub fn feedforward(self) -> MotorFeedforward {
        MotorFeedforward::new(qty!((self.ks_v) V), self.kv_v_s_rad, self.ka_v_s2_rad)
    }

    /// Position PID in volts for a shaft angle in radians. Place the three
    /// closed-loop poles at -1/response for the fitted rigid-axis model
    /// kA*s³ + (kV + kD)*s² + kP*s + kI. Reject negative damping gains.
    pub fn position_pid(self, response: Duration) -> Option<Pid> {
        let rate = response.as_secs_f64().recip();
        let kp = 3. * self.ka_v_s2_rad * rate.powi(2);
        let ki = self.ka_v_s2_rad * rate.powi(3);
        let kd = 3. * self.ka_v_s2_rad * rate - self.kv_v_s_rad;
        [kp, ki, kd]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
            .then(|| Pid::new(kp, ki, kd, None))
    }

    /// PI for shaft velocity (rad/s to volts). Cancel the fitted first-order
    /// pole and specify the desired closed-loop time constant in seconds.
    /// The application must account for loop delay and actuator limits.
    pub fn velocity_pi(self, response: Duration) -> Option<Pid> {
        let seconds = response.as_secs_f64();
        if seconds == 0. {
            return None;
        }
        let kp = self.ka_v_s2_rad / seconds;
        let ki = self.kv_v_s_rad / seconds;
        (kp.is_finite() && ki.is_finite()).then(|| Pid::new(kp, ki, 0., None))
    }
}

fn lookup<T: Copy>(values: &[(u8, T)], key: u8) -> Option<T> {
    values.iter().find(|v| v.0 == key).map(|v| v.1)
}

impl Calibration {
    pub fn drive_diameter(self, fallback: Length) -> Length {
        self.drive_diameter_m
            .map_or(fallback, |diameter| qty!((diameter) m))
    }

    pub fn track_width(self, fallback: Length) -> Length {
        self.track_width_m.map_or(fallback, |width| qty!((width) m))
    }

    pub fn motor(self, port: u8) -> Option<MotorModel> {
        lookup(self.motor_models, port)
    }

    pub fn range(self, tracker: DistanceTracker) -> DistanceTracker {
        match lookup(self.range_sigma_m, tracker.port_number()) {
            Some(sigma) => tracker.with_sigma(qty!((sigma) m)),
            None => tracker,
        }
    }

    pub fn velocity(self, imu_port: u8, config: VelocityConfig) -> VelocityConfig {
        match lookup(self.gyro_sigma_rad_s, imu_port) {
            Some(sigma) => config.with_gyro_rate_sigma(sigma),
            None => config,
        }
    }

    /// Tracking-wheel index in the order supplied to Tracking.
    pub fn wheel<W: crate::tracking::sampling::WheelSource>(
        self,
        index: u8,
        wheel: crate::tracking::odometric::wheel::MountedWheel<W>,
    ) -> crate::tracking::odometric::wheel::MountedWheel<W> {
        match lookup(self.wheel_lever_m, index) {
            Some(lever) => wheel.with_rotation_lever(qty!((lever) m)),
            None => wheel,
        }
    }
}
