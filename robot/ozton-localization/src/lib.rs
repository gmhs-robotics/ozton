//! Pose estimation using tracking observations and field boundaries.

pub use ozton_game as field;
pub mod localizer;

pub use localizer::*;

mod access;
mod feedback {
    //! Pose and relative range feedback for motion consumers.
    use std::time::Duration;

    use ozton_math::{
        geometry::Pose,
        localization::observation::MAX_RANGES,
        uom::si::f64::{Angle, AngularVelocity, Length, Velocity},
    };

    #[derive(Debug, Clone, Copy)]
    pub struct RangeFeedback {
        pub distance: Length,
        pub timestamp: Duration,
    }

    /// One tick of pose at The Origin in X-right/Y-forward metres and CCW radians from +Y.
    #[derive(Debug, Clone, Copy)]
    pub struct Feedback {
        /// Snapshot time on the same monotonic clock as range packets.
        pub time: Duration,
        pub pose: Pose,
        /// Chassis pitch and roll sampled in this tracking frame.
        pub tilt: Option<[Angle; 2]>,
        pub forward_travel: Length,
        pub forward_velocity: Velocity,
        /// Positive toward robot +X (right), metres per second.
        pub lateral_velocity: Velocity,
        pub angular_velocity: AngularVelocity,
        pub ranges: [Option<RangeFeedback>; MAX_RANGES],
        pub reset_accepted: bool,
    }
}
mod localization;
pub use access::{LocalizationEstimate, Travel};
pub use feedback::{Feedback, RangeFeedback};
pub use localization::{
    DriveEncoderUse, Localization, LocalizationBuilder, LocalizationError, OdometrySettings,
    RangeRequired,
};

/// Field-coordinate position covariance in square metres.
pub type PositionCovariance = glam::DMat2;
