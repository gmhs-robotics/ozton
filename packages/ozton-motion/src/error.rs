//! Typed error hierarchy for all motion controllers.
use core::fmt;

use ozton_drivetrain::ChassisFault;
#[cfg(target_os = "vexos")]
use ozton_drivetrain::WheelSpeedError;
use ozton_localization::{Fault as TrackingFault, LocalizationError};

/// Error returned by any motion step or asynchronous motion chain.
#[derive(Debug)]
pub enum MotionError<D> {
    Configuration,
    Unlocalized,
    InvalidFeedback,
    Tracking(TrackingFault),
    ControlGap,
    StageTimeout,
    NoProgress,
    Cancelled,
    Action(Box<dyn core::error::Error>),
    Drive(ChassisFault<D>),
    #[cfg(target_os = "vexos")]
    WheelSpeed(WheelSpeedError),
    StopFailed(D),
    StopFailedAfter {
        cause: Box<Self>,
        stop: D,
    },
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
            #[cfg(target_os = "vexos")]
            Self::WheelSpeed(_) => "wheel_speed_fault",
            Self::StopFailed(_) | Self::StopFailedAfter { .. } => "stop_failed",
        }
    }
}

impl<D: fmt::Debug + fmt::Display> fmt::Display for MotionError<D> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Configuration => f.write_str("invalid motion configuration or target"),
            Self::Unlocalized => f.write_str("localization has no registered starting pose"),
            Self::InvalidFeedback => f.write_str("invalid or missing localization feedback"),
            Self::Tracking(e) => write!(f, "tracking fault: {e:?}"),
            Self::ControlGap => f.write_str("control loop or feedback timing gap exceeded limit"),
            Self::StageTimeout => f.write_str("motion stage timed out"),
            Self::NoProgress => f.write_str("motion made insufficient progress"),
            Self::Cancelled => f.write_str("motion cancelled"),
            Self::Action(error) => write!(f, "motion action failed: {error}"),
            Self::Drive(e) => write!(f, "drive output fault: {e:?}"),
            #[cfg(target_os = "vexos")]
            Self::WheelSpeed(e) => write!(f, "wheel velocity fault: {e:?}"),
            Self::StopFailed(e) => write!(f, "failed to stop drivetrain: {e}"),
            Self::StopFailedAfter { cause, stop } => {
                write!(f, "motion failed ({cause}) and stop failed ({stop})")
            }
        }
    }
}

impl<D: fmt::Debug + fmt::Display> core::error::Error for MotionError<D> {}

impl<D> From<LocalizationError> for MotionError<D> {
    fn from(err: LocalizationError) -> Self {
        match err {
            LocalizationError::Unlocalized => Self::Unlocalized,
            _ => Self::Configuration,
        }
    }
}

impl<D> From<TrackingFault> for MotionError<D> {
    fn from(err: TrackingFault) -> Self {
        Self::Tracking(err)
    }
}

impl<D> From<ChassisFault<D>> for MotionError<D> {
    fn from(err: ChassisFault<D>) -> Self {
        Self::Drive(err)
    }
}

#[cfg(target_os = "vexos")]
impl<D> From<WheelSpeedError> for MotionError<D> {
    fn from(err: WheelSpeedError) -> Self {
        Self::WheelSpeed(err)
    }
}
