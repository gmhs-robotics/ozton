//! Coast-aware stopping and glide envelope calculations.
use std::time::Duration;

use ozton_drivetrain::BrakeMode;
use ozton_math::{
    qty,
    uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, Velocity},
};

/// Stopping policy for finite motions: models natural rolling deceleration so
/// the chassis coasts cleanly into tolerance without overshooting or hard braking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StoppingConfig {
    pub brake_mode: BrakeMode,
    /// Measured rolling deceleration when coasting (`a_coast > 0`).
    pub coast_deceleration: Option<Acceleration>,
    /// Optional overshoot margin above which `BrakeMode::Brake` engages instead of `Coast`.
    pub hard_brake_overshoot: Option<Length>,
    pub position_tolerance: Length,
    pub heading_tolerance: Angle,
    pub velocity_tolerance: Velocity,
    pub angular_velocity_tolerance: AngularVelocity,
    pub settle: Duration,
}

impl Default for StoppingConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl StoppingConfig {
    pub const DEFAULT: Self = Self {
        brake_mode: BrakeMode::Coast,
        coast_deceleration: Some(qty!(1.4 m/s^2)),
        hard_brake_overshoot: None,
        position_tolerance: qty!(0.025 m),
        heading_tolerance: qty!(0.06 rad),
        velocity_tolerance: qty!(0.04 m/s),
        angular_velocity_tolerance: qty!(0.12 rad/s),
        settle: Duration::from_millis(120),
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_brake_mode(mut self, mode: BrakeMode) -> Self {
        self.brake_mode = mode;
        self
    }

    #[must_use]
    pub const fn with_coast_deceleration(mut self, decel: Acceleration) -> Self {
        self.coast_deceleration = Some(decel);
        self
    }

    #[must_use]
    pub const fn without_coast_glide(mut self) -> Self {
        self.coast_deceleration = None;
        self
    }

    #[must_use]
    pub const fn with_hard_brake_overshoot(mut self, margin: Length) -> Self {
        self.hard_brake_overshoot = Some(margin);
        self
    }

    #[must_use]
    pub const fn with_position_tolerance(mut self, value: Length) -> Self {
        self.position_tolerance = value;
        self
    }

    #[must_use]
    pub const fn with_heading_tolerance(mut self, value: Angle) -> Self {
        self.heading_tolerance = value;
        self
    }

    #[must_use]
    pub const fn with_velocity_tolerance(mut self, value: Velocity) -> Self {
        self.velocity_tolerance = value;
        self
    }

    #[must_use]
    pub const fn with_angular_velocity_tolerance(mut self, value: AngularVelocity) -> Self {
        self.angular_velocity_tolerance = value;
        self
    }

    #[must_use]
    pub const fn with_settle(mut self, value: Duration) -> Self {
        self.settle = value;
        self
    }

    /// Predicted stopping distance `v^2 / (2 * a_coast)` under coasting.
    pub fn glide_distance(self, speed_mps: f64) -> f64 {
        let Some(decel) = self.coast_deceleration else {
            return 0.0;
        };
        if decel.value <= 0.0 || !speed_mps.is_finite() {
            return 0.0;
        }
        (speed_mps * speed_mps) / (2.0 * decel.value)
    }

    /// Maximum approach speed `sqrt(2 * a_coast * remaining)` that can coast to a stop
    /// within `remaining` metres without overshooting.
    pub fn coast_speed_limit(self, remaining_m: f64) -> f64 {
        let Some(decel) = self.coast_deceleration else {
            return f64::INFINITY;
        };
        if decel.value <= 0.0 {
            return f64::INFINITY;
        }
        (2.0 * decel.value * remaining_m.max(0.0)).sqrt()
    }

    /// True when cutting power to `Coast` now will glide cleanly to the target.
    pub fn should_release_coast(self, remaining_m: f64, speed_mps: f64) -> bool {
        let Some(decel) = self.coast_deceleration else {
            return false;
        };
        if decel.value <= 0.0 || remaining_m <= 0.0 || speed_mps.abs() <= 0.08 {
            return false;
        }
        let glide = self.glide_distance(speed_mps);
        remaining_m <= glide + self.position_tolerance.value * 0.5
    }

    /// True if predicted glide exceeds the target plus the configured overshoot guard.
    pub fn needs_hard_brake(self, remaining_m: f64, speed_mps: f64) -> bool {
        let Some(margin) = self.hard_brake_overshoot else {
            return false;
        };
        self.glide_distance(speed_mps) > remaining_m.max(0.0) + margin.value
    }

    /// Choose the appropriate `BrakeMode` for an early-release stop.
    pub fn release_brake_mode(self, remaining_m: f64, speed_mps: f64) -> BrakeMode {
        if self.needs_hard_brake(remaining_m, speed_mps) {
            BrakeMode::Brake
        } else {
            self.brake_mode
        }
    }

    pub fn valid(self) -> bool {
        self.coast_deceleration
            .is_none_or(|d| d.value.is_finite() && d.value > 0.0)
            && self
                .hard_brake_overshoot
                .is_none_or(|m| m.value.is_finite() && m.value >= 0.0)
            && [
                self.position_tolerance.value,
                self.heading_tolerance.value,
                self.velocity_tolerance.value,
                self.angular_velocity_tolerance.value,
            ]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coast_envelope_computes_glide_and_release() {
        let cfg = StoppingConfig::new()
            .with_coast_deceleration(qty!(2.0 m/s^2))
            .with_position_tolerance(qty!(0.02 m));
        assert!((cfg.glide_distance(2.0) - 1.0).abs() < 1e-9);
        assert!((cfg.coast_speed_limit(1.0) - 2.0).abs() < 1e-9);
        assert!(cfg.should_release_coast(0.50, 1.414));
        assert!(!cfg.should_release_coast(1.50, 1.414));
    }
}
