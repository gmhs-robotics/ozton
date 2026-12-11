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
