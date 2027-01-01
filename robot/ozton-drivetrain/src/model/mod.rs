//! Drivetrain actuation models.

use glam::DVec2 as Vec2;
use ozton_math::desaturate;

mod command {
    //! Chassis-level commands shared by operator and autonomous controllers.

    use glam::DVec2;
    use ozton_math::uom::si::f64::{AngularVelocity, Velocity};

    use crate::{BrakeMode, Drive, WheelCommand};

    /// Body axes: +X right, +Y forward; positive yaw is counterclockwise.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum ChassisCommand {
        Effort {
            translation: DVec2,
            yaw: f64,
        },
        Velocity {
            lateral: Velocity,
            forward: Velocity,
            yaw: AngularVelocity,
        },
        /// Differential-specific independent actuation (e.g. swing turns).
        Wheels([WheelCommand; 2]),
        Brake(BrakeMode),
    }

    impl ChassisCommand {
        pub const fn effort(x: f64, y: f64, yaw: f64) -> Self {
            Self::Effort {
                translation: DVec2::new(x, y),
                yaw,
            }
        }
    }

    #[derive(thiserror::Error, Debug)]
    pub enum ChassisFault<E> {
        #[error("Invalid chassis command or calibration")]
        InvalidCommand,
        #[error("Command is unsupported by this drivetrain")]
        Unsupported,
        #[error("{0}")]
        Device(E),
    }

    pub(super) fn apply_effort<D: Drive + ?Sized>(
        drive: &mut D,
        translation: DVec2,
        yaw: f64,
    ) -> Result<(), ChassisFault<D::Error>> {
        if !translation.is_finite() || !yaw.is_finite() {
            return Err(ChassisFault::InvalidCommand);
        }
        if translation.x != 0.0 && !drive.supports_lateral() {
            return Err(ChassisFault::Unsupported);
        }
        // Legacy normalized voltage mixing uses clockwise-positive steer.
        drive
            .drive_vector(translation, -yaw)
            .map_err(ChassisFault::Device)
    }
}
pub use command::{ChassisCommand, ChassisFault};

#[cfg(feature = "vex")]
pub(crate) mod actuation {
    //! Motor-group actuation shared by the drivetrain models.

    use ozton_tracking::odometric::{SharedMotors, Wheels};
    use vexide::{
        prelude::Motor,
        smart::{PortError, motor::BrakeMode},
    };

    use crate::{HasBraking, MotorAddress, WheelCommand};

    #[derive(thiserror::Error, Clone, Copy, Debug, PartialEq)]
    pub enum WheelSpeedError {
        #[error("Invalid wheel speed command")]
        InvalidCommand,
        #[error("{0}")]
        Port(#[from] PortError),
    }

    pub(crate) fn drive_commands(
        wheels: &Wheels,
        motors: &mut [SharedMotors],
        commands: &[WheelCommand],
    ) -> Result<(), WheelSpeedError> {
        if commands.len() != motors.len()
            || !wheels.matches(motors)
            || !commands.iter().all(|command| command.is_valid())
        {
            return Err(WheelSpeedError::InvalidCommand);
        }
        let mut result = Ok(());
        for (group, (motors, command)) in motors.iter_mut().zip(commands).enumerate() {
            for (index, motor) in motors.borrow_mut().iter_mut().enumerate() {
                let written = match *command {
                    WheelCommand::Brake(mode) => motor.apply_brake(mode),
                    WheelCommand::Velocity(speed) => wheels
                        .meters_per_turn(group, index, motor)
                        .and_then(|travel| {
                            motor.set_velocity((speed.value * 60.0 / travel).round() as i32)
                        }),
                };
                result = result.and(written);
            }
        }
        result.map_err(WheelSpeedError::Port)
    }

    /// Apply selective stops without duplicating the iteration in each model.
    pub(crate) fn brake_groups(
        groups: &mut [SharedMotors],
        mut select: impl FnMut(MotorAddress) -> Option<crate::BrakeMode>,
    ) -> Result<(), PortError> {
        let mut result = Ok(());
        for (group, motors) in groups.iter_mut().enumerate() {
            for (motor, device) in motors.borrow_mut().iter_mut().enumerate() {
                if let Some(mode) = select(MotorAddress { group, motor }) {
                    result = result.and(device.apply_brake(mode));
                }
            }
        }
        result
    }

    pub(crate) fn normalized_voltage<const N: usize>(
        groups: &mut [SharedMotors; N],
        powers: [f64; N],
    ) -> Result<(), PortError> {
        if powers.iter().any(|power| !power.is_finite()) {
            return coast(groups);
        }
        command_groups(
            groups.iter_mut().zip(ozton_math::desaturate(powers, 1.0)),
            |motor, power| {
                if power == 0.0 {
                    motor.brake(BrakeMode::Coast)
                } else {
                    motor.set_voltage(power * motor.max_voltage())
                }
            },
        )
    }

    pub(crate) fn command_groups<'a, T: Copy>(
        groups: impl IntoIterator<Item = (&'a mut SharedMotors, T)>,
        mut command: impl FnMut(&mut Motor, T) -> Result<(), PortError>,
    ) -> Result<(), PortError> {
        let mut result = Ok(());
        for (group, input) in groups {
            result = result.and(each_motor(&mut group.borrow_mut(), |motor| {
                command(motor, input)
            }));
        }
        result
    }

    pub(crate) fn each_motor(
        motors: &mut [Motor],
        mut command: impl FnMut(&mut Motor) -> Result<(), PortError>,
    ) -> Result<(), PortError> {
        // Every motor must receive the command, including after an earlier failure.
        let mut result = Ok(());
        for motor in motors {
            result = result.and(command(motor));
        }
        result
    }

    pub(crate) fn coast(groups: &mut [SharedMotors]) -> Result<(), PortError> {
        command_groups(groups.iter_mut().zip(std::iter::repeat(())), |motor, ()| {
            motor.brake(BrakeMode::Coast)
        })
    }
}
#[cfg(feature = "vex")]
mod differential;
#[cfg(feature = "vex")]
mod mecanum {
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

        fn apply_command(
            &mut self,
            command: ChassisCommand,
        ) -> Result<(), ChassisFault<PortError>> {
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
}

#[cfg(feature = "vex")]
pub use differential::{Differential, chassis_footprint};
#[cfg(feature = "vex")]
pub use mecanum::Mecanum;

pub use crate::WheelFeedback;
#[cfg(feature = "vex")]
pub use crate::{DriveConfigError, WheelGearing, WheelSpeedError};

/// Normalized robot-relative actuation. Positive Y drives forward, positive X
/// strafes right on holonomic drives, and positive turn rotates right.
pub trait Drive {
    type Error;

    fn drive_vector(&mut self, vector: Vec2, turn: f64) -> Result<(), Self::Error>;

    fn supports_lateral(&self) -> bool {
        false
    }

    fn apply_command(&mut self, command: ChassisCommand) -> Result<(), ChassisFault<Self::Error>> {
        match command {
            ChassisCommand::Effort { translation, yaw } => {
                command::apply_effort(self, translation, yaw)
            }
            ChassisCommand::Brake(crate::BrakeMode::Coast) => {
                self.stop_now().map_err(ChassisFault::Device)
            }
            _ => Err(ChassisFault::Unsupported),
        }
    }

    fn stop_now(&mut self) -> Result<(), Self::Error> {
        self.drive_vector(Vec2::ZERO, 0.0)
    }
}

pub use ozton_tracking::odometric::DriveEncoders;

/// Explicit geometry policy required by field-relative motion.
pub trait MotionGeometry {
    fn footprint(&self) -> Option<crate::Footprint>;
}

impl MotionGeometry for crate::Footprint {
    fn footprint(&self) -> Option<crate::Footprint> {
        Some(*self)
    }
}

/// Explicit permission to use pose motion without a configured footprint.
#[derive(Clone, Copy, Debug, Default)]
pub struct UnboundedMotion;

impl MotionGeometry for UnboundedMotion {
    fn footprint(&self) -> Option<crate::Footprint> {
        None
    }
}

/// A model capable of lateral motion.
pub trait LateralDrive: Drive {}

/// A model that can limit its own commands using its installed actuators' capacity.
pub trait Balancing: Drive {
    fn balance(&self, command: &mut [f64; 2]) -> Result<(), Self::Error>;
}

/// Mix normalized arcade axes into tank commands.
pub fn arcade_mix(throttle: f64, turn: f64) -> [f64; 2] {
    desaturate([throttle + turn, throttle - turn], 1.0)
}

/// Convert two differential wheel commands to forward and turn axes.
pub fn tank_axes([left, right]: [f64; 2]) -> (f64, f64) {
    (left * 0.5 + right * 0.5, left * 0.5 - right * 0.5)
}
