//! Minimal drivetrain composition: model, tracking, and localization.

mod braking;
pub use braking::{BrakeMode, BrakeMotors, HasBraking, MotorAddress, WheelActuation, WheelCommand};
pub mod device {
    //! Hardware-independent actuator and angular feedback capabilities.

    use ozton_math::uom::si::f64::{AngularVelocity, ElectricPotential, Torque};

    use crate::HasBraking;

    /// Voltage-controlled actuator with a known output limit.
    pub trait VoltageOutput {
        type Error;

        fn max_voltage(&self) -> ElectricPotential;
        fn set_voltage(&mut self, voltage: ElectricPotential) -> Result<(), Self::Error>;
    }

    /// An actuator that supports both voltage control and explicit stopping.
    pub trait MotorOutput:
        VoltageOutput + HasBraking<BrakeError = <Self as VoltageOutput>::Error>
    {
    }

    impl<T> MotorOutput for T where
        T: VoltageOutput + HasBraking<BrakeError = <T as VoltageOutput>::Error>
    {
    }

    pub use ozton_tracking::{ReadPosition, SetPosition};

    /// Read angular velocity.
    pub trait ReadVelocity {
        type Error;

        fn velocity(&self) -> Result<AngularVelocity, Self::Error>;
    }

    /// Read actuator load.
    pub trait ReadTorque {
        type Error;

        fn torque(&self) -> Result<Torque, Self::Error>;
    }
}
pub mod model;
pub use model::{
    Balancing, ChassisCommand, ChassisFault, Drive, LateralDrive, MotionGeometry, UnboundedMotion,
};
pub use ozton_math::path::clearance::Footprint;
pub use ozton_tracking::odometric::WheelFeedback;

mod drivetrain {
    //! Assemble a motion model with its independent tracking and localization systems.

    #[cfg(feature = "vex")]
    pub(crate) mod vex {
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
    }

    use ozton_math::geometry::DVec2;

    /// A borrowed drivetrain with a robot-local reference for field targets.
    /// The localization pose remains at the drive origin.
    pub struct OffsetDrivetrain<'a, M, T = (), L = ()> {
        pub drive: &'a mut Drivetrain<M, T, L>,
        pub offset: DVec2,
    }

    /// Drive hardware and feedback shared by every motion.
    /// Pass this bundle to a motion with `.run(&mut drivetrain)`.
    pub struct Drivetrain<M, T = (), L = ()> {
        pub model: M,
        pub tracking: T,
        pub localization: L,
    }

    impl<M, T, L> Drivetrain<M, T, L> {
        /// Bundle the configured hardware and estimator without starting a task.
        pub const fn new(model: M, tracking: T, localization: L) -> Self {
            Self {
                model,
                tracking,
                localization,
            }
        }

        /// Borrow this drivetrain at a point in metres right and forward of its origin.
        #[must_use]
        pub fn at(&mut self, offset: DVec2) -> OffsetDrivetrain<'_, M, T, L> {
            OffsetDrivetrain {
                drive: self,
                offset,
            }
        }
    }
}
#[cfg(feature = "vex")]
pub use drivetrain::vex::MotorGroups;
pub use drivetrain::{Drivetrain, OffsetDrivetrain};
#[cfg(feature = "vex")]
pub(crate) use model::actuation::normalized_voltage;
#[cfg(feature = "vex")]
pub use model::{Differential, Mecanum, actuation::WheelSpeedError, chassis_footprint};
#[cfg(feature = "vex")]
pub use ozton_tracking::odometric::{DriveConfigError, SharedMotors, WheelGearing};

/// Typed drivetrain actuation error.
#[derive(thiserror::Error, Clone, Copy, Debug)]
pub enum DriveError<E> {
    #[error("invalid drivetrain command or geometry")]
    InvalidCommand,
    #[error("unsupported drivetrain command")]
    Unsupported,
    #[error("drivetrain device fault: {0}")]
    Device(E),
}

impl<E> From<ChassisFault<E>> for DriveError<E> {
    fn from(fault: ChassisFault<E>) -> Self {
        match fault {
            ChassisFault::InvalidCommand => Self::InvalidCommand,
            ChassisFault::Unsupported => Self::Unsupported,
            ChassisFault::Device(error) => Self::Device(error),
        }
    }
}
