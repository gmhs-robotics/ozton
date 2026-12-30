//! Minimal drivetrain composition: model, tracking, and localization.

mod braking;
pub use braking::{BrakeMode, BrakeMotors, HasBraking, MotorAddress, WheelActuation, WheelCommand};
pub mod device;
pub mod model;
pub use model::{
    Balancing, ChassisCommand, ChassisFault, Drive, LateralDrive, MotionGeometry, UnboundedMotion,
};
pub use ozton_math::path::clearance::Footprint;
pub use ozton_tracking::odometric::WheelFeedback;

mod drivetrain;
pub use drivetrain::Drivetrain;
#[cfg(feature = "vex")]
pub use drivetrain::vex::MotorGroups;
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
