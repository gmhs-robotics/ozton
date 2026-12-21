//! VEX motor-group traits and braking conversions.

use ozton_math::uom::si::f64::{ElectricPotential, Velocity};
use ozton_tracking::odometric::SharedMotors;
use vexide::{
    prelude::Motor,
    smart::{PortError, motor::BrakeMode},
};

use crate::HasBraking;

/// Access the model's motor groups in their fixed wheel order.
pub trait MotorGroups {
    type WheelSpeeds: AsRef<[Velocity]>;
    type WheelVoltages: AsRef<[ElectricPotential]>;

    fn motor_groups(&self) -> &[SharedMotors];
    fn motor_groups_mut(&mut self) -> &mut [SharedMotors];
}

impl From<crate::BrakeMode> for BrakeMode {
    fn from(mode: crate::BrakeMode) -> Self {
        match mode {
            crate::BrakeMode::Coast => Self::Coast,
            crate::BrakeMode::Brake => Self::Brake,
            crate::BrakeMode::Hold => Self::Hold,
        }
    }
}

impl HasBraking for Motor {
    type BrakeError = PortError;

    fn apply_brake(&mut self, mode: crate::BrakeMode) -> Result<(), Self::BrakeError> {
        self.brake(mode.into())
    }
}
