//! Robot-specific physical motion configuration. All scalar dynamics use SI units.
use std::time::Duration;

use ozton_math::{
    geometry::DVec2,
    uom::si::f64::{Acceleration, Angle, AngularAcceleration, AngularVelocity, Length, Velocity},
};

use crate::{
    Lookahead, StoppingConfig,
    basic::differential::{DriveOptions, DriveTuning},
};

/// Compatibility name for the single stopping policy.
pub type SettlingConfig = StoppingConfig;

/// Kinematic limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionLimits {
    pub wheel_speed: Velocity,
    /// Optional independently characterized wheel acceleration limit.
    pub wheel_acceleration: Option<Acceleration>,
    pub acceleration: Acceleration,
    pub deceleration: Acceleration,
    pub lateral_acceleration: Acceleration,
    pub angular_speed: AngularVelocity,
    /// rad/s²
    pub angular_acceleration: AngularAcceleration,
    /// rad/s²
    pub angular_deceleration: AngularAcceleration,
}

impl Default for MotionLimits {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl MotionLimits {
    pub const DEFAULT: Self = Self {
        wheel_speed: ozton_math::units::qty!(0.50 m/s),
        wheel_acceleration: None,
        acceleration: ozton_math::units::qty!(0.8 m/s^2),
        deceleration: ozton_math::units::qty!(2.0 m/s^2),
        lateral_acceleration: ozton_math::units::qty!(0.8 m/s^2),
        angular_speed: ozton_math::units::qty!(5.0 rad/s),
        angular_acceleration: ozton_math::qty!(8.0 rad/s^2),
        angular_deceleration: ozton_math::qty!(8.0 rad/s^2),
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_wheel_speed(mut self, value: Velocity) -> Self {
        self.wheel_speed = value;
        self
    }

    #[must_use]
    pub const fn with_wheel_acceleration(mut self, value: Acceleration) -> Self {
        self.wheel_acceleration = Some(value);
        self
    }

    #[must_use]
    pub const fn with_acceleration(mut self, value: Acceleration) -> Self {
        self.acceleration = value;
        self
    }

    #[must_use]
    pub const fn with_deceleration(mut self, value: Acceleration) -> Self {
        self.deceleration = value;
        self
    }

    #[must_use]
    pub const fn with_lateral_acceleration(mut self, value: Acceleration) -> Self {
        self.lateral_acceleration = value;
        self
    }

    #[must_use]
    pub const fn with_angular_speed(mut self, value: AngularVelocity) -> Self {
        self.angular_speed = value;
        self
    }

    #[must_use]
    pub const fn with_angular_acceleration(mut self, value: AngularAcceleration) -> Self {
        self.angular_acceleration = value;
        self
    }

    #[must_use]
    pub const fn with_angular_deceleration(mut self, value: AngularAcceleration) -> Self {
        self.angular_deceleration = value;
        self
    }
}

/// Optional feedback rate filtering.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RateFilters {
    pub linear_rate_filter: Duration,
    pub angular_rate_filter: Duration,
}

impl Default for RateFilters {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl RateFilters {
    pub const DEFAULT: Self = Self {
        linear_rate_filter: Duration::from_millis(55),
        angular_rate_filter: Duration::from_millis(55),
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_linear_rate_filter(mut self, value: Duration) -> Self {
        self.linear_rate_filter = value;
        self
    }

    #[must_use]
    pub const fn with_angular_rate_filter(mut self, value: Duration) -> Self {
        self.angular_rate_filter = value;
        self
    }
}

/// Control scheduling and progress deadlines.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionTiming {
    pub period: Duration,
    pub maximum_gap: Duration,
    /// Elapsed time without progress before issuing a diagnostic warning.
    pub progress_timeout: Duration,
    /// Maximum stage duration; exceeding it returns a timeout error.
    pub stage_timeout: Duration,
    pub initialization_settle: Duration,
    pub profiling_slack: Duration,
}

impl Default for MotionTiming {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl MotionTiming {
    pub const DEFAULT: Self = Self {
        period: Duration::from_millis(10),
        maximum_gap: Duration::from_millis(100),
        progress_timeout: Duration::from_millis(2500),
        stage_timeout: Duration::from_secs(8),
        initialization_settle: Duration::from_millis(500),
        profiling_slack: Duration::from_millis(1),
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_period(mut self, value: Duration) -> Self {
        self.period = value;
        self
    }

    #[must_use]
    pub const fn with_maximum_gap(mut self, value: Duration) -> Self {
        self.maximum_gap = value;
        self
    }

    #[must_use]
    pub const fn with_progress_timeout(mut self, value: Duration) -> Self {
        self.progress_timeout = value;
        self
    }

    #[must_use]
    pub const fn with_stage_timeout(mut self, value: Duration) -> Self {
        self.stage_timeout = value;
        self
    }
}

/// Trajectory follower parameters.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub enum PathGuidance {
    /// Geometric pursuit of a robot-centered lookahead circle.
    #[default]
    PurePursuit,
    /// Nonlinear unicycle trajectory tracking (Kanayama/RAMSETE).
    Ramsete { b: f64, zeta: f64 },
    /// Finite-horizon discrete LTV-LQR along the timed unicycle reference.
    /// Weights are inverse squared acceptable state and input errors.
    Lqr { state: [f64; 3], input: [f64; 2] },
}

impl PathGuidance {
    pub const RAMSETE: Self = Self::Ramsete { b: 2.0, zeta: 0.7 };

    pub const LQR: Self = Self::Lqr {
        state: [4.0, 16.0, 4.0],
        input: [1.0, 1.0],
    };

    pub const fn ramsete(controller: ozton_math::following::Ramsete) -> Self {
        let (b, zeta) = controller.parameters();
        Self::Ramsete { b, zeta }
    }

    pub const fn ltv_lqr(controller: ozton_math::following::LtvLqr) -> Self {
        let (state, input) = controller.weights();
        Self::Lqr { state, input }
    }

    fn valid(self) -> bool {
        use ozton_math::following::{LtvLqr, Ramsete};
        match self {
            Self::PurePursuit => true,
            Self::Ramsete { b, zeta } => Ramsete::new(b, zeta).is_some(),
            Self::Lqr { state, input } => LtvLqr::new(state, input).is_some(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathConfig {
    pub guidance: PathGuidance,
    /// Hand off to DriveToPose near the endpoint, allowing turns and reversals.
    pub terminal_pose_correction: bool,
    /// Robot-local point in metres used for the path arrival tolerance.
    pub arrival_reference: DVec2,
    /// Maximum distance a timed reference may lead measured path progress.
    pub maximum_reference_lead: Option<Length>,
    pub lookahead: Lookahead,
    /// Uniform time dilation for timed reference trajectories; pure pursuit is unaffected.
    pub reference_speed_scale: f64,
    /// Cross-track error threshold for a diagnostic warning, not an abort.
    pub maximum_cross_track_error: Length,
    pub progress_distance: Length,
    pub progress_heading: Angle,
    pub progress_heading_weight: Length,
    pub cross_track_clear_fraction: f64,
    pub progress_window_scale: f64,
    pub initial_position_tolerance: Length,
    pub initial_heading_tolerance: Angle,
    pub junction_position_tolerance: Length,
    pub junction_heading_tolerance: Angle,
}

impl Default for PathConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl PathConfig {
    pub const DEFAULT: Self = Self {
        guidance: PathGuidance::PurePursuit,
        terminal_pose_correction: false,
        arrival_reference: DVec2::ZERO,
        maximum_reference_lead: None,
        lookahead: Lookahead::fixed(ozton_math::qty!(0.16 m)),
        reference_speed_scale: 1.0,
        maximum_cross_track_error: ozton_math::qty!(0.20 m),
        progress_distance: ozton_math::qty!(0.002 m),
        progress_heading: ozton_math::qty!(0.01 rad),
        progress_heading_weight: ozton_math::qty!(0.1 m),
        cross_track_clear_fraction: 0.5,
        progress_window_scale: 2.0,
        initial_position_tolerance: ozton_math::qty!(1 in),
        initial_heading_tolerance: ozton_math::qty!(3 deg),
        junction_position_tolerance: ozton_math::qty!(0.000001 m),
        junction_heading_tolerance: ozton_math::qty!(0.04 rad),
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_guidance(mut self, guidance: PathGuidance) -> Self {
        self.guidance = guidance;
        self
    }

    #[must_use]
    pub const fn with_lookahead(mut self, value: Lookahead) -> Self {
        self.lookahead = value;
        self
    }

    #[must_use]
    pub const fn with_reference_speed_scale(mut self, scale: f64) -> Self {
        self.reference_speed_scale = scale;
        self
    }

    #[must_use]
    pub const fn with_maximum_cross_track_error(mut self, value: Length) -> Self {
        self.maximum_cross_track_error = value;
        self
    }
}

/// Point approach behavior.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ApproachConfig {
    /// Fraction of remaining distance projected behind the target pose.
    pub boomerang_lead: f64,
    pub arc_correction_limit: AngularVelocity,
}

impl Default for ApproachConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl ApproachConfig {
    pub const DEFAULT: Self = Self {
        boomerang_lead: 0.6,
        arc_correction_limit: ozton_math::units::qty!(0.35 rad/s),
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_boomerang_lead(mut self, value: f64) -> Self {
        self.boomerang_lead = value;
        self
    }

    #[must_use]
    pub const fn with_arc_correction_limit(mut self, value: AngularVelocity) -> Self {
        self.arc_correction_limit = value;
        self
    }
}

/// Complete, const-friendly robot motion configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionConfig {
    pub tuning: DriveTuning,
    pub limits: MotionLimits,
    pub rates: RateFilters,
    pub settling: StoppingConfig,
    pub timing: MotionTiming,
    pub path: PathConfig,
    pub approach: ApproachConfig,
}

impl Default for MotionConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl MotionConfig {
    pub const DEFAULT: Self = Self {
        tuning: DriveTuning::STANDARD,
        limits: MotionLimits::DEFAULT,
        rates: RateFilters::DEFAULT,
        settling: StoppingConfig::DEFAULT,
        timing: MotionTiming::DEFAULT,
        path: PathConfig::DEFAULT,
        approach: ApproachConfig::DEFAULT,
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_limits(mut self, value: MotionLimits) -> Self {
        self.limits = value;
        self
    }

    #[must_use]
    pub const fn with_rates(mut self, value: RateFilters) -> Self {
        self.rates = value;
        self
    }

    #[must_use]
    pub const fn with_settling(self, value: StoppingConfig) -> Self {
        self.with_stopping(value)
    }

    #[must_use]
    pub const fn with_stopping(mut self, value: StoppingConfig) -> Self {
        self.settling = value;
        self
    }

    #[must_use]
    pub const fn with_timing(mut self, value: MotionTiming) -> Self {
        self.timing = value;
        self
    }

    #[must_use]
    pub const fn with_path(mut self, value: PathConfig) -> Self {
        self.path = value;
        self
    }

    #[must_use]
    pub const fn with_approach(mut self, value: ApproachConfig) -> Self {
        self.approach = value;
        self
    }

    #[must_use]
    pub const fn with_tuning(mut self, value: DriveTuning) -> Self {
        self.tuning = value;
        self
    }

    pub fn valid(self) -> bool {
        self.tuning.valid()
            && self.path.guidance.valid()
            && self.path.arrival_reference.is_finite()
            && self
                .path
                .maximum_reference_lead
                .is_none_or(|lead| lead.value.is_finite() && lead.value > 0.)
            && self.path.lookahead.valid()
            && self.path.reference_speed_scale.is_finite()
            && self.path.reference_speed_scale > 0.0
            && self.path.reference_speed_scale <= 1.0
            && [
                self.path.progress_distance.value,
                self.path.progress_heading.value,
                self.path.progress_heading_weight.value,
                self.path.progress_window_scale,
                self.path.initial_position_tolerance.value,
                self.path.initial_heading_tolerance.value,
                self.path.junction_position_tolerance.value,
                self.path.junction_heading_tolerance.value,
            ]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.0)
            && (0.0..=1.0).contains(&self.path.cross_track_clear_fraction)
            && [
                self.limits.wheel_speed.value,
                self.limits.acceleration.value,
                self.limits.deceleration.value,
                self.limits.lateral_acceleration.value,
                self.limits.angular_speed.value,
                self.limits.angular_acceleration.value,
                self.limits.angular_deceleration.value,
                self.approach.arc_correction_limit.value,
            ]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.0)
            && self.settling.valid()
            && self
                .limits
                .wheel_acceleration
                .is_none_or(|a| a.value.is_finite() && a.value > 0.0)
            && (0.0..1.0).contains(&self.approach.boomerang_lead)
            && !self.timing.period.is_zero()
            && self.timing.maximum_gap >= self.timing.period
            && self.timing.progress_timeout >= self.timing.period
            && self.timing.stage_timeout >= self.timing.period
    }

    pub(crate) const fn options(self, track_width: Length) -> DriveOptions {
        DriveOptions::differential(track_width, self.limits.wheel_speed).with_settling(
            self.settling.position_tolerance,
            self.settling.heading_tolerance,
            self.settling.velocity_tolerance,
            self.settling.angular_velocity_tolerance,
            self.settling.settle,
        )
    }

    /// Apply the same prepared-trajectory constraints during execution.
    pub(crate) fn constrained_for_path(
        mut self,
        mut options: DriveOptions,
        limits: ozton_math::path::Limits,
    ) -> (Self, DriveOptions) {
        self.limits.lateral_acceleration = self
            .limits
            .lateral_acceleration
            .min(limits.lateral_acceleration);
        self.limits.acceleration = self.limits.acceleration.min(limits.acceleration);
        self.limits.deceleration = self.limits.deceleration.min(limits.deceleration);
        self.limits.wheel_acceleration = Some(
            self.limits
                .wheel_acceleration
                .unwrap_or(self.limits.acceleration)
                .min(limits.wheel_acceleration),
        );
        options.maximum_wheel_speed = options.maximum_wheel_speed.min(limits.wheel_speed);
        (self, options)
    }

    pub fn path_limits(self, track_width: Length) -> ozton_math::path::Limits {
        ozton_math::path::Limits::from_units(
            track_width,
            self.limits.wheel_speed,
            self.limits.wheel_speed,
            self.limits.acceleration,
            self.limits.deceleration,
            self.limits.lateral_acceleration,
        )
        .with_wheel_acceleration(
            self.limits
                .wheel_acceleration
                .unwrap_or(self.limits.acceleration),
        )
    }
}
