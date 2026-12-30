//! Pose estimation using tracking observations and field boundaries.

pub use ozton_game as field;
pub mod localizer;

pub use localizer::*;

mod access;
mod feedback;
mod localization;
pub use access::{LocalizationEstimate, Travel};
pub use feedback::{Feedback, RangeFeedback};
pub use localization::{
    DriveEncoderUse, Localization, LocalizationBuilder, LocalizationError, OdometrySettings,
    RangeRequired,
};

/// Field-coordinate position covariance in square metres.
pub type PositionCovariance = glam::DMat2;
