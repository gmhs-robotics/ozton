//! Independent heading hold with per-run dynamic, jerk-free friction-trim learning.
use core::time::Duration;

use ozton_math::{control::Pid, qty, uom::si::f64::Angle};

/// Configuration for optional driver-assist drivetrain friction learning.
#[derive(Clone, Copy, Debug)]
pub struct HeadingLearningConfig {
    pub low_throttle: f64,
    pub high_throttle: f64,
    pub taper_throttle: f64,
    pub maximum_gap: Duration,
    pub derivative_filter: Duration,
    pub throttle_change: f64,
    pub learning_throttle: [f64; 2],
    pub maximum_heading_error: f64,
    pub maximum_yaw_rate: f64,
    pub output_headroom: f64,
    pub combined_output_limit: f64,
    pub maximum_residual: f64,
    /// Steady-state dynamic tracking rate (1/s) after initial convergence.
    pub learning_rate: f64,
    /// Extra initial learning rate (1/s) when a driver run starts fresh, decaying
    /// smoothly as confidence accumulates so initial compensation is brief and gentle.
    pub initial_learning_boost: f64,
    /// Exponential-like decay rate (1/s) on the initial learning boost.
    pub learning_decay: f64,
    /// Smooth ramp duration when engaging feedforward trim on a new straight segment.
    pub engage_ramp: Duration,
    /// Maximum turn-effort slew rate (effort units/s) to prevent engagement jerks.
    pub maximum_turn_slew: f64,
    /// Residual yaw rate (rad/s) below which heading locks after releasing a manual turn.
    pub settle_yaw_rate: f64,
    pub maximum_trim: f64,
}

impl HeadingLearningConfig {
    pub const DEFAULT: Self = Self {
        low_throttle: 0.15,
        high_throttle: 0.70,
        taper_throttle: 0.12,
        maximum_gap: Duration::from_millis(100),
        derivative_filter: Duration::from_millis(30),
        throttle_change: 0.04,
        learning_throttle: [0.08, 0.92],
        maximum_heading_error: 0.15,
        maximum_yaw_rate: 1.0,
        output_headroom: 0.9,
        combined_output_limit: 0.98,
        maximum_residual: 0.08,
        learning_rate: 1.5,
        initial_learning_boost: 4.5,
        learning_decay: 2.5,
        engage_ramp: Duration::from_millis(50),
        maximum_turn_slew: 2.5,
        settle_yaw_rate: 0.35,
        maximum_trim: 0.12,
    };

    pub(crate) fn valid(self) -> bool {
        [
            self.low_throttle,
            self.high_throttle,
            self.taper_throttle,
            self.throttle_change,
            self.learning_throttle[0],
            self.learning_throttle[1],
            self.maximum_heading_error,
            self.maximum_yaw_rate,
            self.output_headroom,
            self.combined_output_limit,
            self.maximum_residual,
            self.learning_rate,
            self.initial_learning_boost,
            self.learning_decay,
            self.maximum_turn_slew,
            self.settle_yaw_rate,
            self.maximum_trim,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v >= 0.0)
            && self.high_throttle > self.low_throttle
            && self.taper_throttle > 0.0
            && self.learning_throttle[0] <= self.learning_throttle[1]
            && !self.maximum_gap.is_zero()
    }
}

impl Default for HeadingLearningConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Independent heading hold assist: owns its PID and optional drivetrain friction trim state.
pub struct HeadingHold {
    target: Option<Angle>,
    controller: Pid,
    maximum_turn: f64,
    learning: Option<HeadingLearningConfig>,
    trim: [[f64; 2]; 2],
    learned_seconds: [f64; 2],
    previous: Option<(Angle, f64)>,
    last_heading: Option<Angle>,
    last_output: f64,
    engaged_time: Duration,
    was_turning: bool,
}

impl HeadingHold {
    pub const fn new(mut controller: Pid, maximum_turn: f64) -> Self {
        controller.reset();
        Self {
            target: None,
            controller,
            maximum_turn,
            learning: None,
            trim: [[0.0; 2]; 2],
            learned_seconds: [0.0; 2],
            previous: None,
            last_heading: None,
            last_output: 0.0,
            engaged_time: Duration::ZERO,
            was_turning: false,
        }
    }

    /// Enable bounded, per-run dynamic friction-trim learning across straight commands.
    #[must_use]
    pub const fn with_friction_learning(mut self) -> Self {
        self.learning = Some(HeadingLearningConfig::DEFAULT);
        self
    }

    #[must_use]
    pub const fn with_learning_config(mut self, config: HeadingLearningConfig) -> Self {
        self.learning = Some(config);
        self
    }

    pub fn clear_learning(&mut self) {
        self.trim = [[0.0; 2]; 2];
        self.learned_seconds = [0.0; 2];
        self.reset();
    }

    pub fn reset(&mut self) {
        self.previous = None;
        self.target = None;
        self.last_heading = None;
        self.last_output = 0.0;
        self.engaged_time = Duration::ZERO;
        self.was_turning = false;
        self.controller.reset();
    }

    fn reset_segment(&mut self) {
        self.previous = None;
        self.target = None;
        self.engaged_time = Duration::ZERO;
        self.controller.reset();
    }

    pub fn update_turn(
        &mut self,
        throttle: f64,
        manual_turn: f64,
        heading: Option<Angle>,
        dt: Duration,
    ) -> f64 {
        let (kp, ki, kd) = self.controller.gains();
        if !throttle.is_finite()
            || !manual_turn.is_finite()
            || ![kp, ki, kd]
                .iter()
                .all(|gain| gain.is_finite() && *gain >= 0.0)
            || !self.maximum_turn.is_finite()
            || !(0.0..=1.0).contains(&self.maximum_turn)
        {
            self.reset();
            return 0.0;
        }
        let valid_heading = heading.filter(|angle| angle.value.is_finite());
        if manual_turn != 0.0 || throttle == 0.0 {
            self.reset_segment();
            self.last_heading = valid_heading;
            self.last_output = manual_turn;
            self.was_turning = manual_turn != 0.0;
            return manual_turn;
        }
        let Some(heading) = valid_heading else {
            self.reset();
            return 0.0;
        };
        let limit = self.maximum_turn.min(throttle.abs());
        self.controller.set_output_limit(Some(limit));
        let Some(config) = self.learning.filter(|config| config.valid()) else {
            let target = *self.target.get_or_insert(heading);
            let out = self
                .controller
                .update_angular(heading.value, target.value, dt);
            self.last_heading = Some(heading);
            self.last_output = out;
            self.was_turning = false;
            return out;
        };

        let wrap = |r: f64| ozton_math::geometry::wrap_heading(qty!((r) rad)).value;
        let seconds = dt.as_secs_f64();
        let prev_heading = self.last_heading.replace(heading);
        let measured_yaw = if seconds > 0.0 && dt <= config.maximum_gap {
            prev_heading.map_or(0.0, |last| wrap(heading.value - last.value) / seconds)
        } else {
            0.0
        };

        // After releasing a manual turn, let residual spin settle before locking target
        // so the assist never snaps backward against driver momentum.
        if self.was_turning && measured_yaw.abs() > config.settle_yaw_rate {
            self.reset_segment();
            let decayed = slew_toward(self.last_output, 0.0, config.maximum_turn_slew, seconds)
                .clamp(-limit, limit);
            self.last_output = decayed;
            return decayed;
        }
        self.was_turning = false;

        let target = *self.target.get_or_insert(heading);
        let speed = throttle.abs();
        let direction = usize::from(throttle < 0.0);
        let high = ((speed - config.low_throttle) / (config.high_throttle - config.low_throttle))
            .clamp(0.0, 1.0);
        let weights = [1.0 - high, high];
        let taper = (speed / config.taper_throttle).min(1.0);
        let raw_bias = (taper
            * (weights[0] * self.trim[direction][0] + weights[1] * self.trim[direction][1]))
            .clamp(-limit, limit);

        let previous = self.previous.replace((heading, throttle));
        let error = wrap(target.value - heading.value);
        if seconds <= 0.0 || dt > config.maximum_gap {
            let out = slew_toward(self.last_output, raw_bias, config.maximum_turn_slew, 0.0)
                .clamp(-limit, limit);
            self.last_output = out;
            return out;
        }

        // Smoothly ramp learned feedforward bias in on straight-segment start (zero jerk).
        self.engaged_time = self.engaged_time.saturating_add(dt);
        let ramp = if config.engage_ramp.is_zero() {
            1.0
        } else {
            (self.engaged_time.as_secs_f64() / config.engage_ramp.as_secs_f64()).min(1.0)
        };
        let bias = raw_bias * ramp;

        let yaw = previous.map_or(0.0, |(last, _)| wrap(heading.value - last.value) / seconds);
        let desired =
            self.controller
                .update_with_rate(error, -yaw, dt, config.derivative_filter, bias);
        let turn = slew_toward(self.last_output, desired, config.maximum_turn_slew, seconds)
            .clamp(-limit, limit);
        self.last_output = turn;

        let slew_saturated = (turn - desired).abs() > 1e-4;
        if ramp >= 1.0
            && !slew_saturated
            && previous.is_some_and(|(_, last)| {
                (last - throttle).abs() < config.throttle_change && last * throttle > 0.0
            })
            && (config.learning_throttle[0]..=config.learning_throttle[1]).contains(&speed)
            && error.abs() < config.maximum_heading_error
            && yaw.abs() < config.maximum_yaw_rate
            && turn.abs() < config.output_headroom * limit
            && speed + turn.abs() < config.combined_output_limit
        {
            let residual = (turn - bias).clamp(-config.maximum_residual, config.maximum_residual);
            let learned = self.learned_seconds[direction];
            let effective_rate = config.learning_rate
                + config.initial_learning_boost / (1.0 + config.learning_decay * learned);
            let step = effective_rate * seconds * residual;
            let norm = weights[0] * weights[0] + weights[1] * weights[1];
            // During initial acquisition, gently seed the unvisited speed bin so
            // subsequent straight drives at different throttles start nearly straight too.
            let bootstrap = (1.0 - (learned / 0.5).clamp(0.0, 1.0)) * 0.5;
            for (i, coefficient) in self.trim[direction].iter_mut().enumerate() {
                let w = weights[i];
                let gain = if bootstrap > 0.0 {
                    (w / norm).max(bootstrap)
                } else {
                    w / norm
                };
                *coefficient =
                    (*coefficient + step * gain).clamp(-config.maximum_trim, config.maximum_trim);
            }
            self.learned_seconds[direction] += seconds;
        }
        turn
    }
}

fn slew_toward(current: f64, target: f64, max_rate: f64, seconds: f64) -> f64 {
    if max_rate <= 0.0 || !max_rate.is_finite() || seconds <= 0.0 {
        return target;
    }
    let delta = max_rate * seconds;
    current + (target - current).clamp(-delta, delta)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_hold() -> HeadingHold {
        HeadingHold::new(Pid::new(1.5, 0.18, 0.045, Some(0.15)), 0.20).with_friction_learning()
    }

    #[test]
    fn fresh_start_has_zero_jerk_and_learns_quickly_then_drives_straight() {
        let mut hold = test_hold();
        let dt = Duration::from_millis(10);
        let dt_s = dt.as_secs_f64();
        let mut heading = 0.0_f64;
        let mut yaw_rate = 0.0_f64;
        let true_pull = 0.055; // Constant friction pull to one side.
        let mut prev_turn = 0.0_f64;
        let mut max_step = 0.0_f64;

        // First tick starts at zero turn (no startup jerk).
        let first = hold.update_turn(0.75, 0.0, Some(qty!((heading) rad)), dt);
        assert_eq!(first, 0.0);

        for _ in 0..150 {
            let turn = hold.update_turn(0.75, 0.0, Some(qty!((heading) rad)), dt);
            max_step = max_step.max((turn - prev_turn).abs());
            prev_turn = turn;
            // Simple damped yaw plant: yaw_dot = k*(turn - pull) - c*yaw_rate.
            yaw_rate += (18.0 * (turn - true_pull) - 8.0 * yaw_rate) * dt_s;
            heading += yaw_rate * dt_s;
        }
        assert!(
            max_step <= HeadingLearningConfig::DEFAULT.maximum_turn_slew * dt_s + 1e-9,
            "turn slew exceeded limit: {max_step}"
        );
        assert!(
            heading.abs() < 0.015,
            "expected straight tracking after learning, got heading={heading:.4} rad"
        );

        // Stop and start a second straight drive at a different speed: should engage smoothly and stay straight.
        assert_eq!(
            hold.update_turn(0.0, 0.0, Some(qty!((heading) rad)), dt),
            0.0
        );
        let start_heading = heading;
        let mut second_max_err = 0.0_f64;
        let mut second_prev_turn = 0.0_f64;
        for _ in 0..80 {
            let turn = hold.update_turn(0.45, 0.0, Some(qty!((heading) rad)), dt);
            assert!(
                (turn - second_prev_turn).abs()
                    <= HeadingLearningConfig::DEFAULT.maximum_turn_slew * dt_s + 1e-9
            );
            second_prev_turn = turn;
            yaw_rate += (18.0 * (turn - true_pull) - 8.0 * yaw_rate) * dt_s;
            heading += yaw_rate * dt_s;
            second_max_err = second_max_err.max((heading - start_heading).abs());
        }
        assert!(
            second_max_err < 0.02,
            "expected near-zero drift on second straight drive, got {second_max_err:.4} rad"
        );
    }

    #[test]
    fn dynamically_adapts_when_friction_changes_mid_run() {
        let mut hold = test_hold();
        let dt = Duration::from_millis(10);
        let dt_s = dt.as_secs_f64();
        let mut heading = 0.0_f64;
        let mut yaw_rate = 0.0_f64;

        for tick in 0..400 {
            let pull = if tick < 150 { 0.05 } else { -0.04 };
            let turn = hold.update_turn(0.70, 0.0, Some(qty!((heading) rad)), dt);
            yaw_rate += (18.0 * (turn - pull) - 8.0 * yaw_rate) * dt_s;
            heading += yaw_rate * dt_s;
        }
        assert!(
            heading.abs() < 0.02,
            "expected re-convergence after mid-run friction change, got {heading:.4} rad"
        );
    }

    #[test]
    fn releasing_manual_turn_while_spinning_does_not_snap_back() {
        let mut hold = test_hold();
        let dt = Duration::from_millis(10);
        let mut heading = 0.0_f64;
        // Driver actively turning right.
        let _ = hold.update_turn(0.5, 0.4, Some(qty!((heading) rad)), dt);
        heading += 0.02; // 2.0 rad/s spin.
        let _ = hold.update_turn(0.5, 0.4, Some(qty!((heading) rad)), dt);
        // Driver releases turn stick while still spinning at 2.0 rad/s.
        heading += 0.02;
        let turn = hold.update_turn(0.5, 0.0, Some(qty!((heading) rad)), dt);
        assert!(
            turn >= 0.0,
            "should smoothly decay turn rather than snapping backward, got {turn}"
        );
    }
}
