//! A result type shared by controller, mechanism, localization, and motion callbacks.

use ozton_drivetrain::{ChassisFault, WheelSpeedError};
use ozton_localization::LocalizationError;
use ozton_motion::MotionError;
use vexide::{controller::ControllerError, smart::PortError};

use crate::mechanism::MechanismError;

pub type ControlResult<T = ()> = Result<T, ControlError>;

#[derive(thiserror::Error, Debug)]
pub enum ControlError {
    #[error("Controller unavailable: {0}")]
    Controller(#[from] ControllerError),
    #[error("{0}")]
    Mechanism(#[from] MechanismError),
    #[error("Drive fault: {0}")]
    Drive(#[from] WheelSpeedError),
    #[error("Smart port fault: {0}")]
    Port(#[from] PortError),
    #[error("Localization fault: {0}")]
    Localization(#[from] LocalizationError),
    #[error("Motion fault: {0}")]
    Motion(#[from] MotionError<PortError>),
}

impl From<ChassisFault<PortError>> for ControlError {
    fn from(error: ChassisFault<PortError>) -> Self {
        Self::Motion(MotionError::Drive(error))
    }
}
