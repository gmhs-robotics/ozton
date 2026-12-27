//! Typed error hierarchy for all motion controllers.

use ozton_drivetrain::{ChassisFault, WheelSpeedError};
use ozton_localization::{Fault as TrackingFault, LocalizationError};

/// Error returned by any motion step or asynchronous motion chain.
#[derive(thiserror::Error, Debug)]
pub enum MotionError<D> {
    #[error("invalid motion configuration or target")]
    Configuration,
    #[error("localization has no registered starting pose")]
    Unlocalized,
    #[error("invalid or missing localization feedback")]
    InvalidFeedback,
    #[error("tracking fault: {0:?}")]
    Tracking(#[from] TrackingFault),
    #[error("control loop or feedback timing gap exceeded limit")]
    ControlGap,
    #[error("motion stage timed out")]
    StageTimeout,
    #[error("motion made insufficient progress")]
    NoProgress,
    #[error("motion cancelled")]
    Cancelled,
    #[error("motion action failed: {0}")]
    Action(#[source] Box<dyn core::error::Error>),
    #[error("drive output fault: {0:?}")]
    Drive(ChassisFault<D>),
    #[error("wheel velocity fault: {0:?}")]
    WheelSpeed(#[from] WheelSpeedError),
    #[error("failed to stop drivetrain: {0}")]
    StopFailed(D),
    #[error("motion failed ({cause}) and stop failed ({stop})")]
    StopFailedAfter { cause: Box<Self>, stop: D },
}

pub type PoseMotionError<D> = MotionError<D>;

impl<D> MotionError<D> {
    pub fn reason(&self) -> &'static str {
        match self {
            Self::Configuration => "configuration",
            Self::Unlocalized => "unlocalized",
            Self::InvalidFeedback => "invalid_feedback",
            Self::Tracking(_) => "tracking_fault",
            Self::ControlGap => "control_gap",
            Self::StageTimeout => "stage_timeout",
            Self::NoProgress => "no_progress",
            Self::Cancelled => "cancelled",
            Self::Action(_) => "action_fault",
            Self::Drive(_) => "drive_fault",
            Self::WheelSpeed(_) => "wheel_speed_fault",
            Self::StopFailed(_) | Self::StopFailedAfter { .. } => "stop_failed",
        }
    }
}

impl<D> From<LocalizationError> for MotionError<D> {
    fn from(err: LocalizationError) -> Self {
        match err {
            LocalizationError::Unlocalized => Self::Unlocalized,
            _ => Self::Configuration,
        }
    }
}

impl<D> From<ChassisFault<D>> for MotionError<D> {
    fn from(err: ChassisFault<D>) -> Self {
        Self::Drive(err)
    }
}
