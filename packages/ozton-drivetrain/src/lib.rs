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
pub use model::{Differential, Mecanum, actuation::WheelSpeedError};
#[cfg(feature = "vex")]
pub use ozton_tracking::odometric::{DriveConfigError, SharedMotors, WheelGearing};

/// Typed drivetrain actuation error.
#[derive(Clone, Copy, Debug)]
pub enum DriveError<E> {
    InvalidCommand,
    Unsupported,
    Device(E),
}

impl<E: core::fmt::Display> core::fmt::Display for DriveError<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidCommand => f.write_str("invalid drivetrain command or geometry"),
            Self::Unsupported => f.write_str("unsupported drivetrain command"),
            Self::Device(error) => write!(f, "drivetrain device fault: {error}"),
        }
    }
}

impl<E: core::fmt::Debug + core::fmt::Display> core::error::Error for DriveError<E> {}

impl<E> From<ChassisFault<E>> for DriveError<E> {
    fn from(fault: ChassisFault<E>) -> Self {
        match fault {
            ChassisFault::InvalidCommand => Self::InvalidCommand,
            ChassisFault::Unsupported => Self::Unsupported,
            ChassisFault::Device(error) => Self::Device(error),
        }
    }
}
