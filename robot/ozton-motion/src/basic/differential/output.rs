use super::*;

impl DifferentialFeedback {
    /// Apply coupled linear/angular command slew constraints without changing the public target API.
    pub fn limit_step(
        &mut self,
        desired: [f64; 2],
        ready: bool,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], bool) {
        if ready {
            self.last_wheels = [0.0; 2];
            return ([0.0; 2], true);
        }
        let width = options.track_width.value;
        let lateral_limit = self.config.limits.lateral_acceleration.value;
        let maximum = options.maximum_wheel_speed.value;
        let desired = desaturate(desired, maximum);
        let yaw = (desired[1] - desired[0]).abs() / width;
        let yaw_scale = if yaw > self.config.limits.angular_speed.value {
            self.config.limits.angular_speed.value / yaw
        } else {
            1.0
        };
        let desired = limit_lateral_acceleration(
            desired.map(|speed| speed * yaw_scale),
            width,
            lateral_limit,
        );
        let current_v = (self.last_wheels[0] + self.last_wheels[1]) * 0.5;
        let current_w = (self.last_wheels[1] - self.last_wheels[0]) / width;
        let desired_v = (desired[0] + desired[1]) * 0.5;
        let desired_w = (desired[1] - desired[0]) / width;
        let seconds = dt.as_secs_f64();
        let slew = |current: f64, target: f64, acceleration: f64, deceleration: f64| {
            let rate = if (current == 0.0 || current.signum() == target.signum())
                && target.abs() > current.abs()
            {
                acceleration
            } else {
                deceleration
            };
            let step = rate * seconds;
            current + (target - current).clamp(-step, step)
        };
        let v = slew(
            current_v,
            desired_v,
            self.config.limits.acceleration.value,
            self.config.limits.deceleration.value,
        );
        let w = slew(
            current_w,
            desired_w,
            self.config.limits.angular_acceleration.value,
            self.config.limits.angular_deceleration.value,
        );
        let desired = [v - w * width * 0.5, v + w * width * 0.5];
        let scale = self.config.limits.wheel_acceleration.map_or(1.0, |limit| {
            let delta = (desired[0] - self.last_wheels[0])
                .abs()
                .max((desired[1] - self.last_wheels[1]).abs());
            if delta > 0.0 {
                (limit.value * seconds / delta).min(1.0)
            } else {
                1.0
            }
        });
        let candidate = core::array::from_fn(|i| {
            self.last_wheels[i] + scale * (desired[i] - self.last_wheels[i])
        });
        self.last_wheels =
            limit_transition(self.last_wheels, candidate, width, maximum, lateral_limit);
        (self.last_wheels, false)
    }
}
