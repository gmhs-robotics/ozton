//! A result type shared by controller, mechanism, localization, and motion callbacks.

use core::{error::Error, fmt};

use ozton_drivetrain::{ChassisFault, WheelSpeedError};
use ozton_localization::LocalizationError;
use ozton_motion::MotionError;
use vexide::{controller::ControllerError, smart::PortError};

use crate::mechanism::MechanismError;

pub type ControlResult<T = ()> = Result<T, ControlError>;

#[derive(Debug)]
pub enum ControlError {
    Controller(ControllerError),
    Mechanism(MechanismError),
    Drive(WheelSpeedError),
    Port(PortError),
    Localization(LocalizationError),
    Motion(MotionError<PortError>),
}

impl fmt::Display for ControlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Controller(error) => write!(f, "Controller unavailable: {error}"),
            Self::Mechanism(error) => error.fmt(f),
            Self::Drive(error) => write!(f, "Drive fault: {error}"),
            Self::Port(error) => write!(f, "Smart port fault: {error}"),
            Self::Localization(error) => write!(f, "Localization fault: {error}"),
            Self::Motion(error) => write!(f, "Motion fault: {error}"),
        }
    }
}

impl Error for ControlError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Controller(error) => Some(error),
            Self::Mechanism(error) => Some(error),
            Self::Drive(error) => Some(error),
            Self::Port(error) => Some(error),
            Self::Localization(error) => Some(error),
            Self::Motion(error) => Some(error),
        }
    }
}

impl From<ControllerError> for ControlError {
    fn from(error: ControllerError) -> Self {
        Self::Controller(error)
    }
}

impl From<MechanismError> for ControlError {
    fn from(error: MechanismError) -> Self {
        Self::Mechanism(error)
    }
}

impl From<WheelSpeedError> for ControlError {
    fn from(error: WheelSpeedError) -> Self {
        Self::Drive(error)
    }
}

impl From<PortError> for ControlError {
    fn from(error: PortError) -> Self {
        Self::Port(error)
    }
}

impl From<ChassisFault<PortError>> for ControlError {
    fn from(error: ChassisFault<PortError>) -> Self {
        Self::Motion(MotionError::Drive(error))
    }
}

impl From<LocalizationError> for ControlError {
    fn from(error: LocalizationError) -> Self {
        Self::Localization(error)
    }
}

impl From<MotionError<PortError>> for ControlError {
    fn from(error: MotionError<PortError>) -> Self {
        Self::Motion(error)
    }
}
