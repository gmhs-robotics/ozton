//! Sample a tuple or array of tracking sources without estimating pose or ranking priority.

use std::{cell::RefCell, rc::Rc, time::Duration};

use futures_util::future::join_all;
use glam::DVec3;
pub use ozton_math::localization::observation::SensorSample;
use ozton_math::{
    localization::observation::{ObservationLayout, ObservationLayoutSource},
    uom::si::f64::{Angle, Length},
};
#[cfg(feature = "vex")]
use vexide::time::LowResolutionTime;

#[cfg(feature = "vex")]
use crate::inertial::{InertialSensorTracking, Orientation};
#[cfg(feature = "vex")]
use crate::odometric::DifferentialTracking;
use crate::{
    Observation, ProvidesDriveEncoders, ProvidesHeading, ProvidesRanges, ProvidesTilt, ReadHeading,
    ReadTilt, TrackingSystem,
    range::{MAX_RANGES, RangeSensorConfig},
};

#[cfg(feature = "vex")]
fn stamp(time: LowResolutionTime) -> Duration {
    time.duration_since(LowResolutionTime::EPOCH)
}

/// A wheel-travel source in meters. A missing observation returns `None`.
pub trait WheelSource {
    fn read_travel(&self) -> Option<Length>;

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
pub enum TrackingError {
    WheelGeometry,
    RangeLayout,
    ImuStartup,
}

pub type TrackingBuildError = TrackingError;

impl std::fmt::Display for TrackingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::WheelGeometry => f.write_str("invalid tracking-wheel geometry"),
            Self::RangeLayout => write!(f, "too many range sources (maximum {MAX_RANGES})"),
            Self::ImuStartup => f.write_str("IMU startup calibration failed"),
        }
    }
}

impl std::error::Error for TrackingError {}

mod sources;
mod tuples;
pub use sources::TrackingSources;
#[doc(hidden)]
pub use sources::{Capture, SourceLayout};

/// Live sources and their raw observations. Pose and estimator state belong to localization.
pub struct Tracking<S> {
    sources: Rc<RefCell<S>>,
    range_layout: Rc<[(usize, RangeSensorConfig)]>,
    wheel_mounts: Rc<[(usize, DVec3)]>,
}

impl<S> Clone for Tracking<S> {
    fn clone(&self) -> Self {
        Self {
            sources: Rc::clone(&self.sources),
            range_layout: Rc::clone(&self.range_layout),
            wheel_mounts: Rc::clone(&self.wheel_mounts),
        }
    }
}

impl<S: TrackingSources> TrackingSystem for Tracking<S> {
    const HAS_SELECTED_DRIVE: bool = S::HAS_SELECTED_DRIVE;

    #[cfg(feature = "vex")]
    fn with_selected_drive<R>(&self, f: impl FnOnce(&DifferentialTracking) -> R) -> Option<R> {
        let sources = self.sources.borrow();
        sources.selected_drive().map(f)
    }
}

impl<S: TrackingSources> ProvidesHeading for Tracking<S> {
    fn heading(&self) -> Option<Angle> {
        self.sources.borrow().heading()
    }
}

impl<S: TrackingSources> ProvidesTilt for Tracking<S> {
    fn tilt(&self) -> Option<[Angle; 2]> {
        self.sources.borrow().tilt()
    }
}

impl<S: TrackingSources> ProvidesRanges for Tracking<S> {
    fn has_ranges(&self) -> bool {
        !self.range_layout.is_empty()
    }
}

impl<S: TrackingSources> ProvidesDriveEncoders for Tracking<S> {
    fn drive_track_width(&self) -> Option<Length> {
        #[cfg(feature = "vex")]
        {
            self.sources
                .borrow()
                .selected_drive()
                .map(DifferentialTracking::track_width)
        }
        #[cfg(not(feature = "vex"))]
        {
            None
        }
    }

    fn read_drive_positions(&self) -> [Option<Length>; 2] {
        #[cfg(feature = "vex")]
        {
            self.sources
                .borrow_mut()
                .selected_drive_mut()
                .map_or([None, None], |drive| {
                    drive.read_wheels().map(|s| s.map(|w| w.position))
                })
        }
        #[cfg(not(feature = "vex"))]
        {
            [None, None]
        }
    }
}

impl<S: TrackingSources> ReadHeading for Tracking<S> {
    fn read_heading(&self) -> Option<Angle> {
        ProvidesHeading::heading(self)
    }
}

impl<S: TrackingSources> ReadTilt for Tracking<S> {
    fn read_tilt(&self) -> Option<[Angle; 2]> {
        ProvidesTilt::tilt(self)
    }
}

impl<S: TrackingSources> ObservationLayoutSource for Tracking<S> {
    fn observation_layout(&self) -> ObservationLayout<'_> {
        Tracking::observation_layout(self)
    }
}

impl<S: TrackingSources> Tracking<S> {
    /// Initialize a tuple or array of sources concurrently (`Tracking::new((a, b, c)).await`).
    pub async fn new(mut sources: S) -> Result<Self, TrackingError> {
        const {
            assert!(
                S::DIFFERENTIAL_COUNT <= 1,
                "tracking may contain at most one differential encoder source"
            );
        }
        if S::DIFFERENTIAL_COUNT != 0 && !S::HAS_SELECTED_DRIVE {
            return Err(TrackingError::WheelGeometry);
        }
        let mut layout = SourceLayout::default();
        sources.describe(&mut layout)?;
        for result in join_all(sources.initialization()).await {
            result?;
        }
        Ok(Self {
            sources: Rc::new(RefCell::new(sources)),
            range_layout: Rc::from(layout.ranges.as_slice()),
            wheel_mounts: Rc::from(layout.wheels),
        })
    }

    pub fn has_ranges(&self) -> bool {
        !self.range_layout.is_empty()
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
        self.sources
            .borrow()
            .diagnostic_imu()?
            .diagnostic_orientation()
    }

    #[cfg(feature = "vex")]
    pub fn imu_telemetry(&self) -> ([f64; 3], [f64; 3]) {
        self.sources.borrow().diagnostic_imu().map_or(
            ([f64::NAN; 3], [f64::NAN; 3]),
            InertialSensorTracking::telemetry,
        )
    }

    #[cfg(feature = "vex")]
    pub fn sample_into<'a>(
        &self,
        occluded_ranges: u8,
        observations: &'a mut Vec<Observation>,
    ) -> SensorSample<'a> {
        self.sample_at_into(
            stamp(LowResolutionTime::now()),
            occluded_ranges,
            observations,
        )
    }

    /// Sample all sources into `observations` at a monotonic timestamp.
    pub fn sample_at_into<'a>(
        &self,
        time: Duration,
        occluded_ranges: u8,
        observations: &'a mut Vec<Observation>,
    ) -> SensorSample<'a> {
        observations.clear();
        self.sources.borrow_mut().capture(&mut Capture::new(
            time,
            occluded_ranges,
            &self.range_layout,
            observations,
        ));
        SensorSample {
            time,
            observations: observations.as_slice(),
        }
    }
}
