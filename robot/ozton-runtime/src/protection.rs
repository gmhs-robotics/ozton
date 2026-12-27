//! Bounded progress and encoder checks shared by mechanisms and motion executors.
use core::{marker::PhantomData, time::Duration};

use ozton_math::{
    control::axis::{AxisDimension, Position, Rotary, Velocity},
    uom::ConstZero,
};

#[derive(thiserror::Error, Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProgressFault {
    #[error("invalid mechanism feedback")]
    InvalidFeedback,
    #[error("encoder position jumped")]
    EncoderJump,
    #[error("mechanism made insufficient progress")]
    NoProgress,
}

/// Positions and speeds follow the axis dimension. A nonzero command must produce
/// signed physical travel before the deadline. Releasing the command rearms a jam;
/// invalid feedback and jumps require explicit acknowledgment with `reset`.
#[derive(Debug, Clone)]
pub struct ProgressGuard<D: AxisDimension = Rotary> {
    dimension: PhantomData<D>,
    minimum_progress: f64,
    maximum_speed: f64,
    timeout: Duration,
    command_deadband: f64,
    previous: Option<f64>,
    anchor: Option<f64>,
    elapsed: Duration,
    direction: f64,
    fault: Option<ProgressFault>,
    velocity: Velocity<D>,
}
impl<D: AxisDimension> ProgressGuard<D> {
    pub const fn new(
        minimum_progress: Position<D>,
        maximum_speed: Velocity<D>,
        timeout: Duration,
    ) -> Self {
        Self {
            dimension: PhantomData,
            minimum_progress: minimum_progress.value,
            maximum_speed: maximum_speed.value,
            timeout,
            command_deadband: 0.05,
            previous: None,
            anchor: None,
            elapsed: Duration::ZERO,
            direction: 0.0,
            fault: None,
            velocity: Velocity::<D>::ZERO,
        }
    }
    pub const fn with_command_deadband(mut self, deadband: f64) -> Self {
        self.command_deadband = deadband;
        self
    }

    pub fn reset(&mut self) {
        self.previous = None;
        self.anchor = None;
        self.elapsed = Duration::ZERO;
        self.direction = 0.0;
        self.fault = None;
        self.velocity = Velocity::<D>::ZERO;
    }
    pub fn velocity(&self) -> Velocity<D> {
        self.velocity
    }
    pub fn fault(&self) -> Option<ProgressFault> {
        self.fault
    }
    pub fn update(
        &mut self,
        position: Position<D>,
        command: f64,
        dt: Duration,
    ) -> Result<(), ProgressFault> {
        let position = position.value;
        if let Some(fault @ (ProgressFault::InvalidFeedback | ProgressFault::EncoderJump)) =
            self.fault
        {
            return Err(fault);
        }
        if !position.is_finite()
            || !command.is_finite()
            || dt.is_zero()
            || !self.minimum_progress.is_finite()
            || self.minimum_progress <= 0.0
            || !self.maximum_speed.is_finite()
            || self.maximum_speed <= 0.0
            || !self.command_deadband.is_finite()
            || self.command_deadband < 0.0
            || self.timeout.is_zero()
        {
            self.fault = Some(ProgressFault::InvalidFeedback);
            return Err(ProgressFault::InvalidFeedback);
        }
        if let Some(last) = self.previous {
            let delta = position - last;
            let seconds = dt.as_secs_f64();
            let velocity = delta / seconds;
            if !velocity.is_finite()
                || delta.abs() > self.maximum_speed * seconds + self.minimum_progress
            {
                self.fault = Some(ProgressFault::EncoderJump);
                return Err(ProgressFault::EncoderJump);
            }
            self.velocity.value = velocity;
        }
        self.previous = Some(position);
        if command.abs() <= self.command_deadband {
            self.anchor = None;
            self.elapsed = Duration::ZERO;
            self.direction = 0.0;
            if self.fault == Some(ProgressFault::NoProgress) {
                self.fault = None;
            }
        }
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        if command.abs() <= self.command_deadband {
            return Ok(());
        }
        let direction = command.signum();
        if self.direction != direction {
            self.anchor = None;
            self.elapsed = Duration::ZERO;
        }
        self.direction = direction;
        let anchor = *self.anchor.get_or_insert(position);
        if (position - anchor) * direction >= self.minimum_progress {
            self.anchor = Some(position);
            self.elapsed = Duration::ZERO;
        } else {
            self.elapsed = self.elapsed.saturating_add(dt);
            if self.elapsed >= self.timeout {
                self.fault = Some(ProgressFault::NoProgress);
                return Err(ProgressFault::NoProgress);
            }
        }
        Ok(())
    }
}
