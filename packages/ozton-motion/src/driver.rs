//! Driver inputs are ordinary motion controllers.
use std::time::Duration;

use ozton_drivetrain::ChassisCommand;
use ozton_math::geometry::DVec2;

use crate::{ControllerFault, MotionController, MotionOutput, RobotState};

fn axes<const N: usize>(input: [f64; N], deadband: f64) -> Result<[f64; N], ControllerFault> {
    if !deadband.is_finite()
        || !(0.0..1.0).contains(&deadband)
        || input.iter().any(|axis| !axis.is_finite())
    {
        return Err(ControllerFault::InvalidInput);
    }
    Ok(
        input
            .map(|axis| ozton_math::control::controller::deadzone(axis.clamp(-1.0, 1.0), deadband)),
    )
}

macro_rules! driver {
    ($name:ident) => {
        #[derive(Clone, Copy, Debug, Default)]
        pub struct $name {
            deadband: f64,
        }

        impl $name {
            pub const fn new() -> Self {
                Self { deadband: 0.0 }
            }

            pub const fn with_deadband(mut self, deadband: f64) -> Self {
                self.deadband = deadband;
                self
            }
        }
    };
}

driver!(Arcade);
driver!(Tank);

impl MotionController for Arcade {
    type Input = (f64, f64);
    type Error = ControllerFault;

    fn step(
        &mut self,
        (forward, turn): Self::Input,
        _: &RobotState,
        _: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        let [forward, turn] = axes([forward, turn], self.deadband)?;
        Ok(MotionOutput::continuous(ChassisCommand::effort(
            0.0, forward, -turn,
        )))
    }
}

impl MotionController for Tank {
    type Input = (f64, f64);
    type Error = ControllerFault;

    fn step(
        &mut self,
        (left, right): Self::Input,
        _: &RobotState,
        _: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        let [left, right] = axes([left, right], self.deadband)?;
        Ok(MotionOutput::continuous(ChassisCommand::effort(
            0.0,
            (left + right) * 0.5,
            (right - left) * 0.5,
        )))
    }
}

/// Input is (right, forward, clockwise turn), as on standard VEX sticks.
#[derive(Clone, Copy, Debug, Default)]
pub struct Holonomic {
    deadband: f64,
    field_centric: bool,
}

impl Holonomic {
    pub const fn new() -> Self {
        Self {
            deadband: 0.0,
            field_centric: false,
        }
    }

    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    pub const fn field_centric(mut self) -> Self {
        self.field_centric = true;
        self
    }
}

impl MotionController for Holonomic {
    type Input = (f64, f64, f64);
    type Error = ControllerFault;

    fn step(
        &mut self,
        (right, forward, turn): Self::Input,
        state: &RobotState,
        _: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        let [right, forward, turn] = axes([right, forward, turn], self.deadband)?;
        let mut translation = DVec2::new(right, forward);
        if self.field_centric {
            let heading = state
                .heading()
                .filter(|h| h.value.is_finite())
                .ok_or(ControllerFault::MissingState)?;
            let (sin, cos) = heading.value.sin_cos();
            translation = DVec2::new(cos * right + sin * forward, -sin * right + cos * forward);
        }
        Ok(MotionOutput::continuous(ChassisCommand::effort(
            translation.x,
            translation.y,
            -turn,
        )))
    }
}

mod heading_corrector;
pub use heading_corrector::{HeadingCorrector, HeadingLearningConfig};

/// Heading feedback decorates a controller, without borrowing the drivetrain.
pub struct HeadingHold<C> {
    inner: C,
    correction: HeadingCorrector,
}

impl<C> HeadingHold<C> {
    pub const fn new(inner: C, pid: ozton_math::control::Pid, maximum_turn: f64) -> Self {
        Self {
            inner,
            correction: HeadingCorrector::with_pid(pid, maximum_turn),
        }
    }

    pub const fn with_adaptive_feedforward(mut self) -> Self {
        self.correction = self.correction.with_adaptive_feedforward();
        self
    }

    pub const fn with_learning(mut self, config: HeadingLearningConfig) -> Self {
        self.correction = self.correction.with_learning(config);
        self
    }

    pub fn clear_learning(&mut self) {
        self.correction.clear_learning();
    }
}

impl<C: MotionController> MotionController for HeadingHold<C> {
    type Input = C::Input;
    type Error = C::Error;

    fn step(
        &mut self,
        input: Self::Input,
        state: &RobotState,
        dt: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        let mut output = self.inner.step(input, state, dt)?;
        if let ChassisCommand::Effort { translation, yaw } = &mut output.command {
            *yaw = -self.correction.turn_with_period(
                translation.y,
                -*yaw,
                state.heading().map(|heading| -heading),
                dt,
            );
        } else {
            self.correction.reset();
        }
        Ok(output)
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.correction.reset();
    }
}

/// Select the axis corresponding to the installed IMU's fore-aft tilt.
#[derive(Clone, Copy)]
pub enum TiltAxis {
    Pitch,
    Roll,
}

/// Driver anti-tip feedback uses only published localization tilt.
pub struct AntiTipController<C> {
    inner: C,
    axis: TiltAxis,
    correction: ozton_math::control::drive::AntiTip,
}

impl<C> AntiTipController<C> {
    pub const fn new(
        inner: C,
        axis: TiltAxis,
        correction: ozton_math::control::drive::AntiTip,
    ) -> Self {
        Self {
            inner,
            axis,
            correction,
        }
    }
}

impl<C: MotionController> MotionController for AntiTipController<C> {
    type Input = C::Input;
    type Error = C::Error;

    fn step(
        &mut self,
        input: Self::Input,
        state: &RobotState,
        dt: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        let mut output = self.inner.step(input, state, dt)?;
        if let ChassisCommand::Effort { translation, .. } = &mut output.command
            && let Some([pitch, roll]) = state.tilt()
        {
            let tilt = match self.axis {
                TiltAxis::Pitch => pitch,
                TiltAxis::Roll => roll,
            };
            translation.y += self.correction.correction(tilt, dt);
        } else {
            self.correction.reset();
        }
        Ok(output)
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.correction.reset();
    }
}
