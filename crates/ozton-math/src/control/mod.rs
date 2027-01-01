//! Hardware-independent control loops.

pub mod axis;
pub mod controller {
    //! Helpers for normalized controller inputs.

    /// The three states of a directional command.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub enum Direction {
        Forward,
        #[default]
        Neutral,
        Back,
    }

    impl Direction {
        /// Decode opposing inputs. Pressing both or neither produces neutral.
        #[must_use]
        pub const fn from_buttons(forward: bool, back: bool) -> Self {
            match (forward, back) {
                (true, false) => Self::Forward,
                (false, true) => Self::Back,
                _ => Self::Neutral,
            }
        }

        /// A signed multiplier for a command magnitude.
        #[must_use]
        pub const fn sign(self) -> i8 {
            match self {
                Self::Forward => 1,
                Self::Neutral => 0,
                Self::Back => -1,
            }
        }
    }

    /// Stateful rising-edge detector for controller buttons.
    #[derive(Clone, Copy, Debug, Default)]
    pub struct ButtonEdge(bool);

    impl ButtonEdge {
        pub fn pressed(&mut self, down: bool) -> bool {
            let previous = core::mem::replace(&mut self.0, down);
            down && !previous
        }
    }

    /// Return `true` only on the rising edge when `pressed` transitions from `false` to `true`.
    pub fn button_edge(held: &mut bool, pressed: bool) -> bool {
        let previous = core::mem::replace(held, pressed);
        pressed && !previous
    }

    /// Zero non-finite or neutral inputs while preserving stick magnitude outside the deadzone.
    pub fn deadzone(value: f64, threshold: f64) -> f64 {
        if value.is_finite() && value.abs() > threshold {
            value
        } else {
            0.0
        }
    }
}
pub mod drive {
    //! Driver command shaping and pitch recovery for differential robots.

    use core::time::Duration;

    use super::{Feedback, Pid};
    use crate::uom::si::f64::{Angle, Frequency};

    /// Limits changes in a normalized command without changing its steady-state value.
    #[derive(Debug, Clone, Copy)]
    pub struct SlewLimiter {
        value: f64,
        rise_per_second: Frequency,
        fall_per_second: Frequency,
    }

    impl SlewLimiter {
        pub const fn new(rise_per_second: Frequency, fall_per_second: Frequency) -> Self {
            Self {
                value: 0.0,
                rise_per_second,
                fall_per_second,
            }
        }

        pub fn update(&mut self, target: f64, dt: Duration) -> f64 {
            let target = target.clamp(-1.0, 1.0);
            let rate = if target.abs() > self.value.abs()
                && (self.value == 0.0 || target.signum() == self.value.signum())
            {
                self.rise_per_second
            } else {
                self.fall_per_second
            };
            let change = rate.value.max(0.0) * dt.as_secs_f64();
            self.value += (target - self.value).clamp(-change, change);
            self.value
        }

        pub const fn value(&self) -> f64 {
            self.value
        }

        pub fn reset(&mut self) {
            self.value = 0.0;
        }
    }

    /// Adds a bounded fore-aft drive correction when pitch exceeds a deadband.
    #[derive(Debug, Clone, Copy)]
    pub struct AntiTip {
        pid: Pid,
        threshold_radians: f64,
        polarity: f64,
        maximum_correction: f64,
    }

    impl AntiTip {
        pub const fn new(
            pid: Pid,
            threshold: Angle,
            polarity: f64,
            maximum_correction: f64,
        ) -> Self {
            Self {
                pid,
                threshold_radians: threshold.value,
                polarity,
                maximum_correction,
            }
        }

        pub fn reset(&mut self) {
            self.pid.reset();
        }

        pub fn correction(&mut self, pitch: Angle, dt: Duration) -> f64 {
            let pitch_radians = pitch.value;
            if !pitch_radians.is_finite()
                || !self.threshold_radians.is_finite()
                || self.threshold_radians < 0.0
                || self.polarity.abs() != 1.0
                || !(0.0..=1.0).contains(&self.maximum_correction)
                || pitch_radians.abs() <= self.threshold_radians
            {
                self.reset();
                return 0.0;
            }
            let excess_tilt =
                pitch_radians.signum() * (pitch_radians.abs() - self.threshold_radians);
            (self.polarity * self.pid.update(excess_tilt, 0.0, dt))
                .clamp(-self.maximum_correction, self.maximum_correction)
        }
    }
}
mod feedforward;
pub mod limits {
    //! Finite travel and arrival limits for position-controlled mechanisms.

    use super::axis::{AxisDimension, Position, Rotary};
    use crate::uom::si::{Dimension, Quantity, SI};

    /// Inclusive travel bounds and an absolute arrival tolerance.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct PositionLimits<D: AxisDimension = Rotary> {
        pub travel: Option<(Position<D>, Position<D>)>,
        pub arrival_tolerance: Position<D>,
    }

    impl<D: AxisDimension> PositionLimits<D> {
        pub const fn new(
            travel: Option<(Position<D>, Position<D>)>,
            arrival_tolerance: Position<D>,
        ) -> Self {
            Self {
                travel,
                arrival_tolerance,
            }
        }

        /// Intersect an optional requested window with fixed hardware endpoints.
        /// A disjoint intersection is invalid and will be rejected by the caller.
        pub fn within(mut self, minimum: Position<D>, maximum: Position<D>) -> Self {
            if !self.valid() {
                return self;
            }
            self.travel = Some(match self.travel {
                Some((lower, upper)) => (
                    if lower < minimum { minimum } else { lower },
                    if upper > maximum { maximum } else { upper },
                ),
                None => (minimum, maximum),
            });
            self
        }

        pub const fn valid(&self) -> bool {
            valid_range(self.travel)
                && self.arrival_tolerance.value.is_finite()
                && self.arrival_tolerance.value >= 0.0
        }

        /// Clamps a target to the configured travel.
        pub fn target(&self, target: Position<D>) -> Position<D> {
            clamp_target(target, self.travel)
        }

        /// Checks arrival against the clamped target. Invalid inputs fail closed.
        pub fn ready(&self, position: Position<D>, target: Position<D>) -> bool {
            self.valid()
                && position.value.is_finite()
                && (position.value - self.target(target).value).abs()
                    <= self.arrival_tolerance.value
        }
    }

    type Bounds<D> = (Quantity<D, SI<f64>, f64>, Quantity<D, SI<f64>, f64>);

    pub const fn valid_range<D: Dimension + ?Sized>(range: Option<Bounds<D>>) -> bool {
        match range {
            Some((min, max)) => {
                min.value.is_finite() && max.value.is_finite() && min.value < max.value
            }
            None => true,
        }
    }

    pub fn clamp_target<D: Dimension + ?Sized>(
        target: Quantity<D, SI<f64>, f64>,
        range: Option<Bounds<D>>,
    ) -> Quantity<D, SI<f64>, f64> {
        if !target.value.is_finite() {
            return target;
        }
        match range {
            Some((min, max)) if valid_range(range) => Quantity {
                value: target.value.clamp(min.value, max.value),
                ..target
            },
            Some(_) => Quantity {
                value: f64::NAN,
                ..target
            },
            None => target,
        }
    }
}
mod pid;

use core::time::Duration;

pub use controller::{ButtonEdge, Direction, button_edge, deadzone};
pub use feedforward::{
    ArmFeedforward, ArmFeedforwardSetpoint, ElevatorFeedforward, ElevatorFeedforwardSetpoint,
    MotorFeedforward, MotorFeedforwardSetpoint,
};
pub use pid::Pid;

/// Feedback ("closed-loop") controller.
pub trait Feedback {
    /// Representation of the system's state.
    type State;

    /// Control signal produced by the loop.
    type Signal;

    /// Updates the feedforward controller's setpoint, producing a new control signal.
    fn update(
        &mut self,
        measurement: Self::State,
        setpoint: Self::State,
        dt: Duration,
    ) -> Self::Signal;
}

/// Feedforward ("open-loop") controller.
pub trait Feedforward {
    /// Representation of the system's state.
    type State;

    /// Control signal produced by the loop.
    type Signal;

    /// Updates the feedforward controller's setpoint, producing a new control signal.
    fn update(&mut self, setpoint: Self::State, dt: Duration) -> Self::Signal;
}

/// Bang-bang controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BangBang {
    magnitude: f64,
}

impl BangBang {
    /// Creates a new bang-bang controller with a given output magnitude.
    pub const fn new(magnitude: f64) -> Self {
        Self { magnitude }
    }

    /// Returns the controller's output magnitude.
    pub const fn magnitude(&self) -> f64 {
        self.magnitude
    }

    /// Sets the controller's output magnitude.
    pub const fn set_magnitude(&mut self, magnitude: f64) {
        self.magnitude = magnitude;
    }

    #[must_use]
    pub const fn with_magnitude(mut self, value: f64) -> Self {
        self.magnitude = value;
        self
    }
}

impl Feedback for BangBang {
    type State = f64;
    type Signal = f64;
    fn update(&mut self, measurement: f64, setpoint: f64, _dt: Duration) -> f64 {
        if measurement < setpoint {
            self.magnitude
        } else {
            0.0
        }
    }
}

/// Take-back-half flywheel velocity controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TakeBackHalf {
    kh: f64,
    tbh: f64,
    integral: f64,
    prev_error: f64,
}

impl TakeBackHalf {
    /// Creates a new TBH controller.
    pub const fn new(kh: f64) -> Self {
        Self {
            kh,
            tbh: 0.0,
            integral: 0.0,
            prev_error: 0.0,
        }
    }

    /// Returns the controller's integral gain (`kh`).
    pub const fn kh(&self) -> f64 {
        self.kh
    }

    /// Sets the controller's integral gain (`kh`).
    pub const fn set_kh(&mut self, kh: f64) {
        self.kh = kh;
    }

    #[must_use]
    pub const fn with_kh(mut self, value: f64) -> Self {
        self.kh = value;
        self
    }
}

impl Feedback for TakeBackHalf {
    type State = f64;
    type Signal = f64;

    fn update(&mut self, measurement: f64, setpoint: f64, _dt: Duration) -> f64 {
        let error = setpoint - measurement;

        self.integral += error * self.kh;

        if error * self.prev_error <= 0.0 {
            self.integral = 0.5 * (self.integral + self.tbh);
            self.tbh = self.integral;
        }

        self.prev_error = error;

        self.integral
    }
}
