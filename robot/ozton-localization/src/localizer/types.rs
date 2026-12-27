use super::*;

/// Cumulative drive positions and heading at a localization sample time.
#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    pub time: Duration,
    pub drive: [Option<Length>; 2],
    pub imu: Option<Angle>,
}

#[derive(thiserror::Error, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    #[error("localization is initializing")]
    Initializing,
    #[error("invalid localization timestamp")]
    Time,
    #[error("invalid localization estimate")]
    InvalidEstimate,
}

/// Sensor recovery does not prove that the robot stayed at its old field position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PoseTrust {
    Unregistered,
    Trusted,
    NeedsRelocalization,
}

#[derive(Debug, Clone, Copy)]
pub struct Config {
    pub maximum_gap: Duration,
    pub estimator: Estimator,
    /// Run the estimator for diagnostics while motion uses dead reckoning.
    pub shadow: bool,
}

impl Config {
    /// Select odometry and an external pose estimator.
    pub const fn new(maximum_gap: Duration, estimator: Estimator, shadow: bool) -> Self {
        Self {
            maximum_gap,
            estimator,
            shadow,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub enum Correction {
    None,
    Accepted,
    Rejected,
    Shadow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DistanceReset {
    Idle,
    Waiting,
    Applied { axes: u8 },
    Rejected,
}

#[derive(Debug, Clone, Copy)]
pub struct Update {
    pub raw: Snapshot,
    pub odometry: Pose,
    pub predicted: Pose,
    pub pose: Pose,
    pub candidate: Option<Pose>,
    pub correction: Correction,
    pub distance_reset: bool,
    /// Independent observed translation constraints: 0, 1 or 2. Heading is never invented.
    pub distance_reset_axes: u8,
    pub reset: DistanceReset,
    pub forward_velocity: f64,
    pub lateral_velocity: f64,
    pub angular_velocity: f64,
    pub ranges: [Option<RangeReport>; MAX_RANGES],
}
