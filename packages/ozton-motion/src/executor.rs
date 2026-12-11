//! Shared operator/autonomous controller command contract.
use std::time::{Duration, Instant};

use ozton_drivetrain::{
    BrakeMode, ChassisCommand, ChassisFault, Drive, Drivetrain, MotionExecution,
};
use ozton_localization::{Feedback, Localization, field::Boundary};
use ozton_math::uom::si::f64::Angle;

use crate::{MotionResult, RunMotion};

/// The immutable estimate available to a controller on this tick.
/// Driver controllers may operate without a localization system.
#[derive(Clone, Copy, Debug, Default)]
pub struct RobotState {
    pub feedback: Option<Feedback>,
}

impl RobotState {
    pub fn heading(self) -> Option<Angle> {
        self.feedback.map(|feedback| feedback.pose.heading)
    }

    pub fn tilt(self) -> Option<[Angle; 2]> {
        self.feedback.and_then(|feedback| feedback.tilt)
    }
}

/// A published estimate, not a hardware sampling interface.
pub trait StateSource {
    fn state(&self) -> RobotState;
}

impl StateSource for () {
    fn state(&self) -> RobotState {
        RobotState::default()
    }
}

impl<B: Boundary> StateSource for Localization<B> {
    fn state(&self) -> RobotState {
        RobotState {
            feedback: self.feedback().ok().flatten(),
        }
    }
}

/// The controller output contains a command and its finite-motion completion state.
#[derive(Clone, Copy, Debug)]
pub struct MotionOutput {
    pub command: ChassisCommand,
    pub complete: bool,
}

impl MotionOutput {
    pub const fn continuous(command: ChassisCommand) -> Self {
        Self {
            command,
            complete: false,
        }
    }

    pub const fn finished(command: ChassisCommand) -> Self {
        Self {
            command,
            complete: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControllerFault {
    InvalidInput,
    MissingState,
}

/// A stateful control law; it never owns hardware or schedules itself.
pub trait MotionController {
    type Input;
    type Error;

    fn step(
        &mut self,
        input: Self::Input,
        state: &RobotState,
        dt: Duration,
    ) -> Result<MotionOutput, Self::Error>;

    fn reset(&mut self) {}
}

impl<C: MotionController + ?Sized> MotionController for &mut C {
    type Input = C::Input;
    type Error = C::Error;

    fn step(
        &mut self,
        input: Self::Input,
        state: &RobotState,
        dt: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        (**self).step(input, state, dt)
    }

    fn reset(&mut self) {
        (**self).reset();
    }
}

#[derive(Debug)]
pub enum StepError<D, C> {
    Timing,
    Controller(C),
    Drive(ChassisFault<D>),
}

/// Timing and actuation owner. A driver loop supplies input each tick;
/// autonomous bound commands are run by the finite-motion lifecycle.
pub struct MotionExecutor {
    period: Duration,
    maximum_gap: Duration,
    last_tick: Option<Instant>,
    last_feedback: Option<(Duration, Instant)>,
}

impl Default for MotionExecutor {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionExecutor {
    pub const fn new() -> Self {
        Self {
            period: Duration::from_millis(10),
            maximum_gap: Duration::from_millis(100),
            last_tick: None,
            last_feedback: None,
        }
    }

    pub const fn with_period(mut self, period: Duration) -> Self {
        self.period = period;
        self
    }

    pub const fn with_feedback_timeout(mut self, maximum_gap: Duration) -> Self {
        self.maximum_gap = maximum_gap;
        self
    }

    /// No bound or read of T: the executor uses only model and localization.
    pub fn step<M: Drive, T, L: StateSource, C: MotionController>(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        controller: &mut C,
        input: C::Input,
    ) -> Result<MotionOutput, StepError<M::Error, C::Error>> {
        let now = Instant::now();
        let dt = self
            .last_tick
            .replace(now)
            .map_or(self.period, |last| now.saturating_duration_since(last));
        if dt.is_zero() || self.period.is_zero() || dt > self.maximum_gap {
            self.stop(drive, controller);
            return Err(StepError::Timing);
        }
        let mut state = drive.localization().state();
        if let Some(feedback) = state.feedback {
            let (_, fresh) = match self.last_feedback {
                Some((time, fresh)) if time == feedback.time => (time, fresh),
                _ => (feedback.time, now),
            };
            self.last_feedback = Some((feedback.time, fresh));
            if now.saturating_duration_since(fresh) > self.maximum_gap {
                state.feedback = None;
            }
        }
        let output = match controller.step(input, &state, dt) {
            Ok(output) => output,
            Err(error) => {
                self.stop(drive, controller);
                return Err(StepError::Controller(error));
            }
        };
        if let Err(error) = drive.apply_command(output.command) {
            self.stop(drive, controller);
            return Err(StepError::Drive(error));
        }
        Ok(output)
    }

    /// Release output and discard transient controller/timing state.
    pub fn stop<M: Drive, T, L, C: MotionController>(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        controller: &mut C,
    ) {
        controller.reset();
        self.last_tick = None;
        self.last_feedback = None;
        if drive
            .apply_command(ChassisCommand::Brake(BrakeMode::Brake))
            .is_err()
        {
            let _ = drive.model.stop_now();
        }
    }

    /// Run a bound autonomous motion using the canonical sequence lifecycle.
    pub async fn run<D: MotionExecution, R: RunMotion>(
        &mut self,
        drive: &mut D,
        motion: R,
    ) -> MotionResult<D> {
        motion
            .with_execution_timing(self.period, self.maximum_gap)
            .run(drive)
            .await
    }
}
