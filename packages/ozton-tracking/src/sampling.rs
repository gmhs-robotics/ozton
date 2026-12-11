//! Sample a tuple or list of tracking sources without estimating pose.

use std::time::Duration;

use futures_util::future::join_all;
use glam::DVec3;
pub use ozton_math::localization::observation::SensorSample;
use ozton_math::{
    localization::observation::{ObservationLayout, ObservationLayoutSource},
    uom::si::f64::Length,
};
#[cfg(feature = "vex")]
use vexide::time::LowResolutionTime;

#[cfg(feature = "vex")]
use crate::{
    HasDriveWheels,
    inertial::{InertialSensorTracking, Orientation},
    odometric::{DifferentialTracking, DriveEncoders},
};
use crate::{
    HasRange, Observation, ReadHeading, ReadTilt, TrackingSystem,
    range::{MAX_RANGES, RangeSensorConfig},
};

#[cfg(feature = "vex")]
fn stamp(time: LowResolutionTime) -> Duration {
    time.duration_since(LowResolutionTime::EPOCH)
}

/// A wheel-travel source in meters. A missing observation returns None.
pub trait WheelSource {
    fn read_travel(&self) -> Option<Length>;

    /// Performs any configuration checks before the source is installed.
    fn valid(&self) -> bool {
        true
    }
}

impl WheelSource for () {
    fn read_travel(&self) -> Option<Length> {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackingBuildError {
    WheelGeometry,
    RangeLayout,
    ImuStartup,
}

impl std::fmt::Display for TrackingBuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::WheelGeometry => f.write_str("invalid tracking-wheel geometry"),
            Self::RangeLayout => write!(f, "too many range sources (maximum {MAX_RANGES})"),
            Self::ImuStartup => f.write_str("IMU startup calibration failed"),
        }
    }
}

impl std::error::Error for TrackingBuildError {}

mod sources;
mod tuples;
pub use sources::TrackingSources;
use sources::{HeadingSources, RangeSources, TiltSources};
mod roles;
#[doc(hidden)]
pub use roles::RangeRole;
pub use roles::{RangeBank, Sources};
#[doc(hidden)]
pub use sources::{Capture, SourceLayout};

/// Live sources and their observations. Pose and estimator state belong to localization.
pub struct Tracking<S> {
    sources: S,
    range_layout: arrayvec::ArrayVec<(usize, RangeSensorConfig), MAX_RANGES>,
    wheel_mounts: Vec<(usize, DVec3)>,
    observations: Vec<Observation>,
}

impl Tracking<()> {
    /// Start a role-based tracking builder.
    pub const fn builder() -> Sources {
        Sources::new()
    }
}

impl<S: TrackingSources> TrackingSystem for Tracking<S> {
    const HAS_SELECTED_DRIVE: bool = S::HAS_SELECTED_DRIVE;

    #[cfg(feature = "vex")]
    fn selected_drive(&self) -> Option<&DifferentialTracking> {
        self.sources.selected_drive()
    }
}

impl<S: HeadingSources> ReadHeading for Tracking<S> {
    fn read_heading(&self) -> Option<ozton_math::uom::si::f64::Angle> {
        self.sources.heading()
    }
}

impl<S: TiltSources> ReadTilt for Tracking<S> {
    fn read_tilt(&self) -> Option<[ozton_math::uom::si::f64::Angle; 2]> {
        self.sources.tilt()
    }
}

impl<S: RangeSources> HasRange for Tracking<S> {}

impl<S: TrackingSources> ObservationLayoutSource for Tracking<S> {
    fn observation_layout(&self) -> ObservationLayout<'_> {
        Tracking::observation_layout(self)
    }
}

impl<S: TrackingSources> Tracking<S> {
    /// Initialize the tuple or list of sources concurrently before the first sample.
    pub async fn new(mut sources: S) -> Result<Self, TrackingBuildError> {
        const {
            assert!(
                S::DIFFERENTIAL_COUNT <= 1,
                "tracking may contain at most one differential encoder source"
            );
            assert!(
                S::GUARANTEED_RANGE_COUNT <= MAX_RANGES,
                "tracking exceeds the supported number of range sources"
            );
        }
        let mut layout = SourceLayout::default();
        sources.describe(&mut layout)?;
        for result in join_all(sources.initialization()).await {
            result?;
        }
        Ok(Self {
            observations: Vec::with_capacity(S::SOURCE_COUNT),
            range_layout: layout.ranges,
            sources,
            wheel_mounts: layout.wheels,
        })
    }
}

#[cfg(feature = "vex")]
impl<H: TrackingSources, R: RangeRole, E: TrackingSources> HasDriveWheels
    for Tracking<Sources<(DifferentialTracking,), H, R, E>>
{
    fn calibrated_drive(&self) -> &DifferentialTracking {
        &self.sources.drive.0
    }

    fn calibrated_drive_mut(&mut self) -> &mut DifferentialTracking {
        &mut self.sources.drive.0
    }
}

#[cfg(feature = "vex")]
impl<S> DriveEncoders for Tracking<S>
where
    Self: HasDriveWheels,
{
    fn track_width(&self) -> Length {
        self.calibrated_drive().track_width()
    }

    fn tracking_positions(&mut self) -> [Option<Length>; 2] {
        self.calibrated_drive_mut()
            .read_wheels()
            .map(|sample| sample.map(|sample| sample.position))
    }
}

impl<S: TrackingSources> Tracking<S> {
    pub fn sources(&self) -> &S {
        &self.sources
    }

    pub fn observation_layout(&self) -> ObservationLayout<'_> {
        ObservationLayout {
            wheels: &self.wheel_mounts,
            ranges: &self.range_layout,
        }
    }

    pub fn wheel_mounts(&self) -> &[(usize, DVec3)] {
        &self.wheel_mounts
    }

    #[cfg(feature = "vex")]
    pub fn diagnostic_orientation(&self) -> Option<Orientation> {
        self.sources.diagnostic_imu()?.diagnostic_orientation()
    }

    #[cfg(feature = "vex")]
    pub fn imu_telemetry(&self) -> ([f64; 3], [f64; 3]) {
        self.sources.diagnostic_imu().map_or(
            ([f64::NAN; 3], [f64::NAN; 3]),
            InertialSensorTracking::telemetry,
        )
    }

    #[cfg(feature = "vex")]
    pub fn sample(&mut self, occluded_ranges: u8) -> SensorSample<'_> {
        self.sample_at(stamp(LowResolutionTime::now()), occluded_ranges)
    }

    /// Sample all sources at a timestamp from the caller's monotonic clock.
    pub fn sample_at(&mut self, time: Duration, occluded_ranges: u8) -> SensorSample<'_> {
        self.observations.clear();
        self.sources.capture(&mut Capture::new(
            time,
            occluded_ranges,
            &self.range_layout,
            &mut self.observations,
        ));
        SensorSample {
            time,
            observations: &self.observations,
        }
    }
}
