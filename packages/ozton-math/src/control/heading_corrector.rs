//! Heading hold for straight arcade commands.

use core::time::Duration;

use crate::{control::Pid, uom::si::f64::Angle};

/// Holds the heading captured when straight driving starts. Manual steering,
/// stopping and invalid IMU feedback release the captured heading.
pub struct HeadingCorrector {
    target: Option<Angle>,
    controller: Pid,
    maximum_turn: f64,
    adaptive: bool,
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
            adaptive: false,
            trim: [[0.0; 2]; 2],
            previous: None,
        }
    }

    /// Enable bounded, RAM-only feedback learning across straight commands.
    pub const fn with_adaptive_feedforward(mut self) -> Self {
        self.adaptive = true;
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
        if !self.adaptive {
            return self
                .controller
                .update_angular(heading.value, target.value, dt);
        }

        // Gain-scheduled additive trim models both breakaway friction and
        // running asymmetry. IMU yaw identifies differential, not common-mode,
        // effort. Direction-specific coefficients avoid mixing reverse friction.
        let speed = throttle.abs();
        let direction = usize::from(throttle < 0.0);
        let high = ((speed - 0.15) / 0.55).clamp(0.0, 1.0);
        let weights = [1.0 - high, high];
        let taper = (speed / 0.12).min(1.0);
        let bias = (taper
            * (weights[0] * self.trim[direction][0] + weights[1] * self.trim[direction][1]))
            .clamp(-limit, limit);
        let previous = self.previous.replace((heading, throttle));
        let wrap = |r: f64| crate::geometry::wrap_heading(crate::qty!((r) rad)).value;
        let error = wrap(target.value - heading.value);
        let seconds = dt.as_secs_f64();
        if seconds <= 0.0 || seconds > 0.1 {
            return bias;
        }
        let yaw = previous.map_or(0.0, |(last, _)| wrap(heading.value - last.value) / seconds);
        let turn =
            self.controller
                .update_with_rate(error, -yaw, dt, Duration::from_millis(30), bias);
        // Transfer a small fraction of residual feedback into feedforward.
        // Do not learn through reversals, abrupt stick changes, large turns,
        // large disturbances, clipping or near-zero commands.
        if previous.is_some_and(|(_, last)| (last - throttle).abs() < 0.04 && last * throttle > 0.0)
            && (0.08..=0.85).contains(&speed)
            && error.abs() < 0.15
            && yaw.abs() < 1.0
            && turn.abs() < 0.9 * limit
            && speed + turn.abs() < 0.98
        {
            let residual = (turn - bias).clamp(-0.08, 0.08);
            let norm = weights[0] * weights[0] + weights[1] * weights[1];
            for (coefficient, weight) in self.trim[direction].iter_mut().zip(weights) {
                *coefficient =
                    (*coefficient + 1.5 * seconds * residual * weight / norm).clamp(-0.12, 0.12);
            }
        }
        turn
    }
}

#[cfg(test)]
mod tests {

    use super::*;
    fn angle(degrees: f64) -> Option<Angle> {
        Some(crate::qty!((degrees) deg))
    }
    fn hold() -> HeadingCorrector {
        HeadingCorrector::new(1.5, 0.2)
    }

    #[test]
    fn left_and_right_drift_correct_with_same_yaw_sign_in_forward_and_reverse() {
        for throttle in [0.6, -0.6] {
            let mut hold = hold();
            assert_eq!(hold.turn(throttle, 0.0, angle(0.0)), 0.0);
            assert!(hold.turn(throttle, 0.0, angle(-5.0)) > 0.0);
            assert!(hold.turn(throttle, 0.0, angle(5.0)) < 0.0);
            assert_eq!(hold.turn(throttle, 0.0, angle(0.0)), 0.0);
        }
    }

    #[test]
    fn manual_turn_stop_fault_and_reset_release_heading() {
        let mut hold = hold();
        hold.turn(0.6, 0.0, angle(0.0));
        assert_eq!(hold.turn(0.6, 0.3, angle(20.0)), 0.3);
        assert_eq!(hold.turn(0.6, 0.0, angle(30.0)), 0.0);
        assert_eq!(hold.turn(0.0, 0.0, angle(40.0)), 0.0);
        assert_eq!(hold.turn(0.6, 0.0, angle(50.0)), 0.0);
        assert_eq!(hold.turn(0.6, 0.0, None), 0.0);
        assert_eq!(hold.turn(0.6, 0.0, angle(60.0)), 0.0);
        assert_eq!(hold.turn(0.6, 0.0, Some(crate::qty!((f64::NAN) rad))), 0.0);
        assert_eq!(hold.turn(0.6, 0.0, angle(70.0)), 0.0);
        hold.reset();
        assert_eq!(hold.turn(0.6, 0.0, angle(80.0)), 0.0);
    }

    #[test]
    fn adaptive_trim_survives_stop_and_turn_but_not_clear() {
        let mut hold = hold().with_adaptive_feedforward();
        hold.turn(0.2, 0.0, angle(0.0));
        for _ in 0..200 {
            hold.turn(0.2, 0.0, angle(-2.0));
        }
        hold.turn(0.0, 0.0, angle(-2.0));
        let learned = hold.turn(0.2, 0.0, angle(10.0));
        assert!(learned > 0.01 && learned <= 0.12);
        assert_eq!(hold.turn(0.2, 0.3, angle(10.0)), 0.3);
        assert_eq!(hold.turn(-0.2, 0.0, angle(20.0)), 0.0);
        hold.reset();
        assert!((hold.turn(0.2, 0.0, angle(30.0)) - learned).abs() < 1e-9);
        assert_eq!(hold.turn(0.2, 0.0, None), 0.0);
        hold.clear_learning();
        assert_eq!(hold.turn(0.2, 0.0, angle(40.0)), 0.0);
    }

    #[test]
    fn adaptive_trim_respects_low_throttle_and_manual_commands() {
        let mut hold = hold().with_adaptive_feedforward();
        hold.trim = [[0.12; 2]; 2];
        assert!(hold.turn(0.01, 0.0, angle(0.0)).abs() <= 0.01);
        assert_eq!(hold.turn(0.0, 0.0, angle(0.0)), 0.0);
        assert_eq!(hold.turn(0.2, -0.5, angle(0.0)), -0.5);
    }

    #[test]
    fn correction_wraps_and_stays_bounded_at_low_and_full_throttle() {
        let mut hold = hold();
        hold.turn(1.0, 0.0, angle(359.0));
        let turn = hold.turn(1.0, 0.0, angle(1.0));
        assert!(turn < 0.0 && turn.abs() < 0.06);
        assert_eq!(hold.turn(1.0, 0.0, angle(90.0)), -0.2);
        assert_eq!(hold.turn(0.05, 0.0, angle(90.0)), -0.05);
    }
}
