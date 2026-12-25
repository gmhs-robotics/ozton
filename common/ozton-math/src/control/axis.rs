//! SI dimensions for linear and rotary control models.
use crate::uom::si::{self, Dimension, Quantity, SI};

mod sealed {
    pub trait Sealed {}
}

/// Selects the position, velocity and acceleration dimensions of a control axis.
pub trait AxisDimension: sealed::Sealed + Copy {
    type Position: Dimension + ?Sized;
    type Velocity: Dimension + ?Sized;
    type Acceleration: Dimension + ?Sized;
}

/// A mechanism with angular travel.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Rotary;

/// A mechanism with linear travel.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Linear;

impl sealed::Sealed for Rotary {}
impl sealed::Sealed for Linear {}

impl AxisDimension for Rotary {
    type Position = si::angle::Dimension;
    type Velocity = si::angular_velocity::Dimension;
    type Acceleration = si::angular_acceleration::Dimension;
}

impl AxisDimension for Linear {
    type Position = si::length::Dimension;
    type Velocity = si::velocity::Dimension;
    type Acceleration = si::acceleration::Dimension;
}

pub type Position<D> = Quantity<<D as AxisDimension>::Position, SI<f64>, f64>;
pub type Velocity<D> = Quantity<<D as AxisDimension>::Velocity, SI<f64>, f64>;
pub type Acceleration<D> = Quantity<<D as AxisDimension>::Acceleration, SI<f64>, f64>;

use core::time::Duration;

use super::{Feedforward, MotorFeedforward, MotorFeedforwardSetpoint, Pid};
use crate::uom::si::{electric_potential::volt, f64::ElectricPotential};

/// Builder-style settings for an axis with typed position limits and voltage.
/// Call `build()` to validate settings before running the controller.
#[derive(Debug, Clone, Copy)]
pub struct AxisConfig<D: AxisDimension = Rotary> {
    pub pid: Pid,
    pub feedforward: MotorFeedforward<D>,
    pub derivative_filter: Duration,
    pub maximum_voltage: ElectricPotential,
    pub position_limits: Option<(Position<D>, Position<D>)>,
}

impl Default for AxisConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl AxisConfig {
    /// Starts a rotary axis with zero gains, no limits, and a 12 V cap.
    pub const fn new() -> Self {
        Self::with_defaults()
    }
}

impl AxisConfig<Linear> {
    /// Starts a linear axis with zero gains, no limits, and a 12 V cap.
    pub const fn linear() -> Self {
        Self::with_defaults()
    }
}

impl<D: AxisDimension> AxisConfig<D> {
    const fn with_defaults() -> Self {
        Self {
            pid: Pid::new(0.0, 0.0, 0.0, None),
            feedforward: MotorFeedforward::new(crate::qty!(0 V), 0.0, 0.0),
            derivative_filter: Duration::ZERO,
            maximum_voltage: crate::qty!(12 V),
            position_limits: None,
        }
    }

    #[must_use]
    pub const fn with_pid(mut self, pid: Pid) -> Self {
        self.pid = pid;
        self
    }

    #[must_use]
    pub const fn with_feedforward(mut self, feedforward: MotorFeedforward<D>) -> Self {
        self.feedforward = feedforward;
        self
    }

    #[must_use]
    pub const fn with_derivative_filter(mut self, filter: Duration) -> Self {
        self.derivative_filter = filter;
        self
    }

    #[must_use]
    pub const fn with_maximum_voltage(mut self, voltage: ElectricPotential) -> Self {
        self.maximum_voltage = voltage;
        self
    }

    #[must_use]
    pub const fn with_position_limits(mut self, bottom: Position<D>, top: Position<D>) -> Self {
        self.position_limits = Some((bottom, top));
        self
    }

    /// Validates settings before creating the controller.
    pub const fn build(self) -> Option<AxisController<D>> {
        AxisController::new(self)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct AxisSample<D: AxisDimension = Rotary> {
    pub position: Position<D>,
    pub velocity: Velocity<D>,
}

#[derive(Debug, Clone, Copy)]
pub enum Target<D: AxisDimension = Rotary> {
    Position {
        position: Position<D>,
        velocity: Velocity<D>,
        acceleration: Acceleration<D>,
    },
    Velocity {
        velocity: Velocity<D>,
        acceleration: Acceleration<D>,
    },
}

#[derive(Debug, Clone, Copy)]
pub struct AxisController<D: AxisDimension = Rotary> {
    config: AxisConfig<D>,
    position_tolerance: f64,
    maximum_gap: Option<Duration>,
    position_mode: Option<bool>,
}

impl<D: AxisDimension> AxisController<D> {
    pub const fn new(mut config: AxisConfig<D>) -> Option<Self> {
        let (kp, ki, kd) = config.pid.gains();
        let (ks, kv, ka) = config.feedforward.constants();
        let values = [kp, ki, kd, ks.value, kv, ka];
        let mut i = 0;
        while i < values.len() {
            if !values[i].is_finite() {
                return None;
            }
            i += 1;
        }
        if let Some(range) = config.pid.integration_range()
            && (!range.is_finite() || range <= 0.0)
        {
            return None;
        }
        if !config.maximum_voltage.value.is_finite() || config.maximum_voltage.value <= 0.0 {
            return None;
        }
        if let Some((min, max)) = config.position_limits
            && (!min.value.is_finite() || !max.value.is_finite() || min.value >= max.value)
        {
            return None;
        }
        config
            .pid
            .set_output_limit(Some(config.maximum_voltage.value));
        config.pid.reset();
        Some(Self {
            config,
            position_tolerance: 0.0,
            maximum_gap: None,
            position_mode: None,
        })
    }

    /// Adds a position deadband. Invalid values fail closed on update.
    /// Stationary targets inside the deadband produce zero volts; callers choose braking.
    #[must_use]
    pub const fn with_position_tolerance(mut self, tolerance: Position<D>) -> Self {
        self.position_tolerance = tolerance.value;
        self
    }

    /// Rejects stale control ticks; omit only when timing is managed externally.
    #[must_use]
    pub const fn with_maximum_gap(mut self, gap: Duration) -> Self {
        self.maximum_gap = Some(gap);
        self
    }

    pub fn reset(&mut self) {
        self.config.pid.reset();
        self.position_mode = None;
    }

    pub fn update(
        &mut self,
        sample: AxisSample<D>,
        target: Target<D>,
        dt: Duration,
    ) -> Option<ElectricPotential> {
        let valid_target = match target {
            Target::Position {
                position,
                velocity,
                acceleration,
            } => [position.value, velocity.value, acceleration.value]
                .iter()
                .all(|v| v.is_finite()),
            Target::Velocity {
                velocity,
                acceleration,
            } => [velocity.value, acceleration.value]
                .iter()
                .all(|v| v.is_finite()),
        };
        if !valid_target || !self.position_tolerance.is_finite() || self.position_tolerance < 0.0 {
            self.reset();
            return None;
        }
        let (measurement, setpoint, velocity, acceleration, position_mode) = match target {
            Target::Position {
                position,
                velocity,
                acceleration,
            } => {
                let setpoint = self
                    .config
                    .position_limits
                    .map_or(position.value, |(min, max)| {
                        position.value.clamp(min.value, max.value)
                    });
                (
                    sample.position.value,
                    setpoint,
                    velocity,
                    acceleration,
                    true,
                )
            }
            Target::Velocity {
                velocity,
                acceleration,
            } => (
                sample.velocity.value,
                velocity.value,
                velocity,
                acceleration,
                false,
            ),
        };
        if dt.is_zero()
            || self.maximum_gap.is_some_and(|gap| dt > gap)
            || ![
                sample.position.value,
                sample.velocity.value,
                setpoint,
                velocity.value,
                acceleration.value,
            ]
            .iter()
            .all(|value| value.is_finite())
        {
            self.reset();
            return None;
        }
        if self.position_mode != Some(position_mode) {
            self.config.pid.reset();
            self.position_mode = Some(position_mode);
        }
        if self.position_tolerance > 0.0
            && position_mode
            && (setpoint - measurement).abs() <= self.position_tolerance
            && velocity.value == 0.0
            && acceleration.value == 0.0
        {
            self.config.pid.reset();
            return Some(ElectricPotential::new::<volt>(0.0));
        }
        let feedforward = self.config.feedforward.update(
            MotorFeedforwardSetpoint {
                velocity,
                acceleration,
            },
            dt,
        );
        if !feedforward.value.is_finite() {
            self.reset();
            return None;
        }
        let output = self.config.pid.update_filtered(
            measurement,
            setpoint,
            dt,
            self.config.derivative_filter,
            feedforward.value,
        );
        if !output.is_finite() {
            self.reset();
            return None;
        }
        let limited = self.config.position_limits.is_some_and(|(min, max)| {
            (sample.position <= min && output < 0.0) || (sample.position >= max && output > 0.0)
        });
        if limited {
            self.config.pid.reset();
            Some(ElectricPotential::new::<volt>(0.0))
        } else {
            Some(ElectricPotential::new::<volt>(output))
        }
    }
}
