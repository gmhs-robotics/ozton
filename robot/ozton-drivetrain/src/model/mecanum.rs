use std::{cell::RefCell, rc::Rc};

use glam::DVec2;
use ozton_tracking::odometric::{SharedMotors, register_motor_group};
use vexide::{prelude::Motor, smart::PortError};

use super::{ChassisCommand, ChassisFault, Drive, LateralDrive, command::apply_effort};
use crate::{BrakeMode, BrakeMotors, HasBraking, MotorAddress, MotorGroups};

/// Motor groups in front-left, front-right, back-left, back-right order.
pub struct Mecanum {
    motors: [SharedMotors; 4],
}

impl Mecanum {
    pub fn new<const FL: usize, const FR: usize, const BL: usize, const BR: usize>(
        front_left: [Motor; FL],
        front_right: [Motor; FR],
        back_left: [Motor; BL],
        back_right: [Motor; BR],
    ) -> Self {
        let motors: [SharedMotors; 4] = [
            Rc::new(RefCell::new(front_left)),
            Rc::new(RefCell::new(front_right)),
            Rc::new(RefCell::new(back_left)),
            Rc::new(RefCell::new(back_right)),
        ];
        for group in &motors {
            register_motor_group(group);
        }
        Self { motors }
    }
}

impl MotorGroups for Mecanum {
    type WheelSpeeds = [ozton_math::uom::si::f64::Velocity; 4];
    type WheelVoltages = [ozton_math::uom::si::f64::ElectricPotential; 4];

    fn motor_groups(&self) -> &[SharedMotors] {
        &self.motors
    }

    fn motor_groups_mut(&mut self) -> &mut [SharedMotors] {
        &mut self.motors
    }
}

impl Drive for Mecanum {
    type Error = PortError;

    fn drive_vector(&mut self, vector: DVec2, turn: f64) -> Result<(), PortError> {
        crate::normalized_voltage(&mut self.motors, mix(vector.x, vector.y, turn))
    }

    fn supports_lateral(&self) -> bool {
        true
    }

    fn apply_command(&mut self, command: ChassisCommand) -> Result<(), ChassisFault<PortError>> {
        match command {
            ChassisCommand::Effort { translation, yaw } => apply_effort(self, translation, yaw),
            ChassisCommand::Brake(mode) => self.apply_brake(mode).map_err(ChassisFault::Device),
            _ => Err(ChassisFault::Unsupported),
        }
    }
}

impl HasBraking for Mecanum {
    type BrakeError = PortError;

    fn apply_brake(&mut self, mode: BrakeMode) -> Result<(), Self::BrakeError> {
        self.brake_motors(|_| Some(mode))
    }
}

impl BrakeMotors for Mecanum {
    fn brake_motors(
        &mut self,
        select: impl FnMut(MotorAddress) -> Option<BrakeMode>,
    ) -> Result<(), Self::BrakeError> {
        crate::model::actuation::brake_groups(&mut self.motors, select)
    }
}

impl LateralDrive for Mecanum {}

fn mix(strafe: f64, forward: f64, turn: f64) -> [f64; 4] {
    [
        forward + strafe + turn,
        forward - strafe - turn,
        forward - strafe + turn,
        forward + strafe - turn,
    ]
}
