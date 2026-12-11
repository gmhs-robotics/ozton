//! Motion access to the physical model and published localization, independent of tracking.
use std::time::Instant;

use ozton_localization::LocalizationEstimate;
use ozton_math::uom::si::f64::{Length, Velocity};
use vexide::smart::PortError;

use super::{MotionExecution, RangeResetDrive};
use crate::{
    BrakeMode, BrakeMotors, ChassisCommand, ChassisFault, Drive, Drivetrain, Footprint,
    WheelSpeedError,
    model::{Differential, MotionGeometry},
};

#[derive(Clone, Copy, Debug)]
pub enum DriveMotionFault {
    Output(PortError),
    Brake(PortError),
    InvalidCommand,
}

impl std::fmt::Display for DriveMotionFault {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Output(error) => write!(f, "Could not command drive motors ({error})"),
            Self::Brake(error) => write!(f, "Could not stop drive motors ({error})"),
            Self::InvalidCommand => f.write_str("Invalid drivetrain command or wheel geometry"),
        }
    }
}

impl std::error::Error for DriveMotionFault {}

impl From<PortError> for DriveMotionFault {
    fn from(error: PortError) -> Self {
        Self::Output(error)
    }
}

impl From<WheelSpeedError> for DriveMotionFault {
    fn from(error: WheelSpeedError) -> Self {
        match error {
            WheelSpeedError::Port(port) => Self::Output(port),
            _ => Self::InvalidCommand,
        }
    }
}

impl<G: MotionGeometry, T, L: LocalizationEstimate> MotionExecution
    for Drivetrain<Differential<G>, T, L>
{
    type Error = DriveMotionFault;

    fn track_width(&self) -> Length {
        self.model
            .track_width()
            .unwrap_or(ozton_math::qty!((f64::NAN) m))
    }

    fn footprint(&self) -> Option<Footprint> {
        self.model.footprint()
    }

    fn drive_wheels(&mut self, speeds: [Velocity; 2]) -> Result<(), Self::Error> {
        self.model.drive_wheel_speeds(speeds).map_err(Into::into)
    }

    fn apply_motion_command(&mut self, command: ChassisCommand) -> Result<(), Self::Error> {
        self.model
            .apply_command(command)
            .map_err(|error| match error {
                ChassisFault::Device(error) => DriveMotionFault::Output(error),
                _ => DriveMotionFault::InvalidCommand,
            })
    }

    fn brake(&mut self) -> Result<(), Self::Error> {
        self.model.stop_now().map_err(DriveMotionFault::Brake)
    }

    fn emergency_brake(&mut self) -> Result<(), Self::Error> {
        self.model
            .brake_all(BrakeMode::Brake)
            .map_err(DriveMotionFault::Brake)
    }

    fn wait_until(&mut self, deadline: Instant) -> impl std::future::Future<Output = ()> {
        vexide::time::sleep_until(deadline)
    }

    fn motion_active(&self) -> bool {
        vexide::competition::mode() == vexide::competition::CompetitionMode::Autonomous
    }
}

impl<G: MotionGeometry, T, L: LocalizationEstimate> RangeResetDrive
    for Drivetrain<Differential<G>, T, L>
{
}
