//! Heading hold for straight arcade commands.

use core::time::Duration;

use ozton_math::{control::Pid, uom::si::f64::Angle};

/// Configuration for optional driver-assist trim learning.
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
    pub learning_rate: f64,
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
        learning_throttle: [0.08, 0.85],
        maximum_heading_error: 0.15,
        maximum_yaw_rate: 1.0,
        output_headroom: 0.9,
        combined_output_limit: 0.98,
        maximum_residual: 0.08,
        learning_rate: 1.5,
        maximum_trim: 0.12,
    };

    fn valid(self) -> bool {
        [
            self.low_throttle, self.high_throttle, self.taper_throttle,
            self.throttle_change, self.learning_throttle[0], self.learning_throttle[1],
            self.maximum_heading_error, self.maximum_yaw_rate, self.output_headroom,
            self.combined_output_limit, self.maximum_residual, self.learning_rate,
            self.maximum_trim,
        ].into_iter().all(|v| v.is_finite() && v >= 0.0)
            && self.high_throttle > self.low_throttle
            && self.taper_throttle > 0.0
            && self.learning_throttle[0] <= self.learning_throttle[1]
            && !self.maximum_gap.is_zero()
    }
}

impl Default for HeadingLearningConfig {
    fn default() -> Self { Self::DEFAULT }
}

/// Holds the heading captured when straight driving starts. Manual steering,
/// stopping and invalid IMU feedback release the captured heading.
pub struct HeadingCorrector {
    target: Option<Angle>,
    controller: Pid,
    maximum_turn: f64,
    learning: Option<HeadingLearningConfig>,
    // Independent low/high-throttle trims for each travel direction.
    trim: [[f64; 2]; 2],
    previous: Option<(Angle, f64)>,
}

impl HeadingCorrector {
    pub const fn new(gain: f64, maximum_turn: f64) -> Self {
        Self::with_pid(Pid::new(gain, 0.0, 0.0, None), maximum_turn)
    }

    pub const fn with_pid(mut controller: Pid, maximum_turn: f64) -> Self {
        controller.reset();
        Self {
            target: None,
            controller,
            maximum_turn,
            learning: None,
            trim: [[0.0; 2]; 2],
            previous: None,
        }
    }

    /// Enable bounded, RAM-only feedback learning across straight commands.
    pub const fn with_adaptive_feedforward(mut self) -> Self {
        self.learning = Some(HeadingLearningConfig::DEFAULT);
        self
    }

    pub const fn with_learning(mut self, config: HeadingLearningConfig) -> Self {
        self.learning = Some(config);
        self
    }

    /// Discard learned drivetrain trim as well as the current heading lock.
    pub fn clear_learning(&mut self) {
        self.trim = [[0.0; 2]; 2];
        self.reset();
    }

    /// Release the heading lock, but retain the learned drivetrain trim.
    pub fn reset(&mut self) {
        self.previous = None;
        self.target = None;
        self.controller.reset();
    }

    /// Returns arcade turn input. Heading uses clockwise-positive rotation;
    /// positive arcade turn makes the left side faster and the right side slower.
    pub fn turn(&mut self, throttle: f64, manual_turn: f64, heading: Option<Angle>) -> f64 {
        self.turn_with_period(throttle, manual_turn, heading, Duration::from_millis(10))
    }

    pub fn turn_with_period(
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
        if manual_turn != 0.0 || throttle == 0.0 {
            self.reset();
            return manual_turn;
        }
        let Some(heading) = heading.filter(|angle| angle.value.is_finite()) else {
            self.reset();
            return 0.0;
        };
        let target = *self.target.get_or_insert(heading);
        // Keep both sides in the requested travel direction, even at low throttle.
        let limit = self.maximum_turn.min(throttle.abs());
        self.controller.set_output_limit(Some(limit));
        let Some(config) = self.learning.filter(|config| config.valid()) else {
            return self.controller.update_angular(heading.value, target.value, dt);
        };

        // Gain-scheduled additive trim models both breakaway friction and
        // running asymmetry. IMU yaw identifies differential, not common-mode,
        // effort. Direction-specific coefficients avoid mixing reverse friction.
        let speed = throttle.abs();
        let direction = usize::from(throttle < 0.0);
        let high = ((speed - config.low_throttle) / (config.high_throttle - config.low_throttle)).clamp(0.0, 1.0);
        let weights = [1.0 - high, high];
        let taper = (speed / config.taper_throttle).min(1.0);
        let bias = (taper
            * (weights[0] * self.trim[direction][0] + weights[1] * self.trim[direction][1]))
            .clamp(-limit, limit);
        let previous = self.previous.replace((heading, throttle));
        let wrap = |r: f64| ozton_math::geometry::wrap_heading(ozton_math::qty!((r) rad)).value;
        let error = wrap(target.value - heading.value);
        let seconds = dt.as_secs_f64();
        if seconds <= 0.0 || dt > config.maximum_gap {
            return bias;
        }
        let yaw = previous.map_or(0.0, |(last, _)| wrap(heading.value - last.value) / seconds);
        let turn =
            self.controller
                .update_with_rate(error, -yaw, dt, config.derivative_filter, bias);
        // Transfer a small fraction of residual feedback into feedforward.
        // Do not learn through reversals, abrupt stick changes, large turns,
        // large disturbances, clipping or near-zero commands.
        if previous.is_some_and(|(_, last)| (last - throttle).abs() < config.throttle_change && last * throttle > 0.0)
            && (config.learning_throttle[0]..=config.learning_throttle[1]).contains(&speed)
            && error.abs() < config.maximum_heading_error
            && yaw.abs() < config.maximum_yaw_rate
            && turn.abs() < config.output_headroom * limit
            && speed + turn.abs() < config.combined_output_limit
        {
            let residual = (turn - bias).clamp(-config.maximum_residual, config.maximum_residual);
            let norm = weights[0] * weights[0] + weights[1] * weights[1];
            for (coefficient, weight) in self.trim[direction].iter_mut().zip(weights) {
                *coefficient =
                    (*coefficient + config.learning_rate * seconds * residual * weight / norm).clamp(-config.maximum_trim, config.maximum_trim);
            }
        }
        turn
    }
}
