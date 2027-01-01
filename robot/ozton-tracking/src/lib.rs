//! Robot localization and tracking sources.
//!
//! Tracking sources report raw timestamped observations without estimating pose
//! or ranking source priority.

pub mod absolute {
    //! Field-referenced observations.
    pub use ozton_math::localization::observation::PoseObservation;
}
#[cfg(all(feature = "vex", feature = "logging"))]
#[doc(hidden)]
pub mod hardware;
pub mod inertial;
mod measurement {
    //! The per-source measurement sink.

    use std::time::Duration;

    use crate::{Measurement, Observation};

    /// The sampling instant and output sink for one source. A source can emit any
    /// combination of measurements and can leave the sink empty when unavailable.
    pub struct MeasurementSink<'a> {
        pub time: Duration,
        pub range_occluded: bool,
        /// This source's index among registered range sources, if it has range geometry.
        pub range_index: Option<usize>,
        pub(crate) source: usize,
        pub(crate) observations: &'a mut Vec<Observation>,
    }

    impl MeasurementSink<'_> {
        pub fn push(&mut self, measurement: Measurement) {
            let time = match measurement {
                Measurement::Range(range) => range.timestamp,
                Measurement::AbsolutePose(pose) => pose.time,
                _ => self.time,
            };
            self.observations.push(Observation {
                source: self.source,
                time,
                measurement,
            });
        }
    }
}
pub mod mount;
pub mod odometric;
pub mod range;

#[cfg(feature = "vex")]
mod sensor_catalog {
    include!(concat!(env!("OUT_DIR"), "/sensors.rs"));
}
pub mod sampling;
pub mod sensor;

pub use measurement::MeasurementSink;
pub use mount::Mounted;
pub use ozton_math::localization::observation::{
    DisplacementObservation, HeadingObservation, Measurement, Observation, ReadHeading, ReadTilt,
    TracksForwardTravel, TracksHeading, TracksPosition, TracksVelocity,
};
pub use sampling::{Tracking, TrackingBuildError, TrackingError, TrackingSources};
pub use sensor::{ReadPosition, SetPosition};

/// Data capability: source set can report heading.
pub trait ProvidesHeading {
    fn heading(&self) -> Option<ozton_math::uom::si::f64::Angle>;
}

/// Data capability: source set can report chassis pitch/roll tilt.
pub trait ProvidesTilt {
    fn tilt(&self) -> Option<[ozton_math::uom::si::f64::Angle; 2]>;
}

/// Data capability: source set includes range sensors.
pub trait ProvidesRanges {
    fn has_ranges(&self) -> bool;
}

/// Data capability: source set can report calibrated differential drive encoders.
pub trait ProvidesDriveEncoders {
    fn drive_track_width(&self) -> Option<ozton_math::uom::si::f64::Length>;
    fn read_drive_positions(&self) -> [Option<ozton_math::uom::si::f64::Length>; 2];
}

/// A tracking configuration.
pub trait TrackingSystem {
    const HAS_SELECTED_DRIVE: bool = false;

    #[doc(hidden)]
    #[cfg(feature = "vex")]
    fn with_selected_drive<R>(
        &self,
        f: impl FnOnce(&odometric::DifferentialTracking) -> R,
    ) -> Option<R> {
        let _ = f;
        None
    }
}

/// Explicit no-op tracking type for drivetrains without odometry.
#[derive(Default, Debug, Clone, Copy, Eq, PartialEq, Hash)]
pub struct NoTracking;

impl TrackingSystem for NoTracking {}
impl TrackingSystem for () {}

impl ProvidesHeading for NoTracking {
    fn heading(&self) -> Option<ozton_math::uom::si::f64::Angle> {
        None
    }
}
impl ProvidesHeading for () {
    fn heading(&self) -> Option<ozton_math::uom::si::f64::Angle> {
        None
    }
}
impl ProvidesTilt for NoTracking {
    fn tilt(&self) -> Option<[ozton_math::uom::si::f64::Angle; 2]> {
        None
    }
}
impl ProvidesTilt for () {
    fn tilt(&self) -> Option<[ozton_math::uom::si::f64::Angle; 2]> {
        None
    }
}
impl ProvidesRanges for NoTracking {
    fn has_ranges(&self) -> bool {
        false
    }
}
impl ProvidesRanges for () {
    fn has_ranges(&self) -> bool {
        false
    }
}
impl ProvidesDriveEncoders for NoTracking {
    fn drive_track_width(&self) -> Option<ozton_math::uom::si::f64::Length> {
        None
    }
    fn read_drive_positions(&self) -> [Option<ozton_math::uom::si::f64::Length>; 2] {
        [None, None]
    }
}
impl ProvidesDriveEncoders for () {
    fn drive_track_width(&self) -> Option<ozton_math::uom::si::f64::Length> {
        None
    }
    fn read_drive_positions(&self) -> [Option<ozton_math::uom::si::f64::Length>; 2] {
        [None, None]
    }
}

/// Optional one-time startup for a source that needs calibration or device readiness.
pub type SourceInitialization<'a> = Option<
    std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), sampling::TrackingError>> + 'a>>,
>;

/// A tracking source emits timestamped measurements without estimating pose.
pub trait TrackingSource: Sized {
    const DIFFERENTIAL_ENCODERS: bool = false;

    fn heading(&self) -> Option<ozton_math::uom::si::f64::Angle> {
        None
    }

    fn tilt(&self) -> Option<[ozton_math::uom::si::f64::Angle; 2]> {
        None
    }

    #[cfg(feature = "vex")]
    fn drive_source(&self) -> Option<&odometric::DifferentialTracking> {
        None
    }

    #[cfg(feature = "vex")]
    fn drive_source_mut(&mut self) -> Option<&mut odometric::DifferentialTracking> {
        None
    }

    fn initialize(&mut self) -> SourceInitialization<'_> {
        None
    }

    fn sample(&mut self, sink: &mut MeasurementSink<'_>);

    fn wheel_projection(&self) -> Option<glam::DVec3> {
        None
    }

    fn range_mount(&self) -> Option<range::RangeSensorConfig> {
        None
    }

    #[doc(hidden)]
    #[cfg(feature = "vex")]
    fn inertial(&self) -> Option<&inertial::InertialSensorTracking> {
        None
    }
}
