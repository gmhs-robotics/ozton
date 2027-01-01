//! Measurements shared by tracking sources and pose estimators.

use core::time::Duration;

use glam::DVec3;

use crate::uom::si::f64::{Angle, Length};

mod absolute {
    //! Field-referenced measurements, such as a fix reported by a GPS receiver.

    use core::time::Duration;

    use glam::DVec2;

    use crate::uom::si::f64::Angle;

    /// Observation of the chassis origin in field metres and counterclockwise heading.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct PoseObservation {
        pub time: Duration,
        pub position: DVec2,
        pub heading: Option<Angle>,
    }
}
mod capabilities {
    use glam::DVec2;

    use crate::uom::si::f64::Angle;

    /// A tracking system that localizes a robot's 2D position.
    ///
    /// This trait defines a system for tracking and reporting the position of a mobile robot in a
    /// 2D environment. The process of localizing a mobile robot's position is also commonly known
    /// as odometry.
    ///
    /// # Coordinate System
    ///
    /// Report The Origin's position in a fixed surveyed field frame with +X right and +Y forward.
    /// Body-mounted points use the same axes with The Origin at (0, 0, 0) and +Z up.
    /// Use metres for interoperability with localization, paths and autonomous commands.
    pub trait TracksPosition {
        /// Returns The Origin's field position: X right, Y forward, in metres.
        fn position(&self) -> DVec2;
    }

    /// A tracking system that tracks a robot's absolute orientation.
    ///
    /// This trait defines a system for tracking and reporting the orientation (heading) of a mobile
    /// robot in a 2D environment. The robot's orientation refers to its direction of travel relative
    /// to a fixed reference frame.
    ///
    /// # Angle System
    ///
    /// Heading zero faces +Y forward. Positive yaw turns left (CCW about +Z).
    /// A +90-degree heading faces -X; -90 degrees faces +X.
    pub trait TracksHeading {
        /// Returns the robot's orientation bounded from [0, 2π] radians.
        fn heading(&self) -> Angle;
    }

    /// A tracking system that tracks a robot's linear and angular velocity.
    ///
    /// # Units
    ///
    /// - Linear velocity is measured in *wheel units per second*. In this instance, *wheel units*
    ///   refer to whatever units the user measured their wheel diameter with.
    ///
    /// - Angular velocity is measured in *radians per second*.
    pub trait TracksVelocity {
        /// Returns the robot's estimated linear velocity in wheel units per second.
        fn linear_velocity(&self) -> f64;

        /// Returns the robot's estimated angular velocity in radians per second.
        fn angular_velocity(&self) -> f64;
    }

    /// A tracking system that tracks a robot's signed forward wheel travel.
    ///
    /// # Units
    ///
    /// Units are expected to be returned in *wheel units* — the same units that were used to measure the
    /// robot's wheel diameter.
    pub trait TracksForwardTravel {
        /// Returns the signed forward wheel travel of the robot in wheel units.
        ///
        /// Positive values indicate forward movement from the origin of tracking, while negative
        /// values indicate backwards movement from the origin.
        fn forward_travel(&self) -> f64;
    }

    /// A source capable of measuring heading in the library's CCW convention.
    /// None means the installed source is temporarily unavailable, not absent.
    pub trait ReadHeading {
        fn read_heading(&self) -> Option<Angle>;
    }

    /// A source capable of measuring both chassis pitch and roll, in radians.
    pub trait ReadTilt {
        fn read_tilt(&self) -> Option<[Angle; 2]>;
    }
}
mod range;

pub use absolute::PoseObservation;
pub use capabilities::*;
pub use range::{MAX_RANGES, RangeModel, RangeObservation, RangeRoles, RangeSensorConfig};

/// Observations captured on the same tick, in source order.
pub struct SensorSample<'a> {
    pub time: Duration,
    pub observations: &'a [Observation],
}

/// Fixed geometry keyed by the source indices used in samples.
#[derive(Clone, Copy, Default)]
pub struct ObservationLayout<'a> {
    pub wheels: &'a [(usize, DVec3)],
    pub ranges: &'a [(usize, RangeSensorConfig)],
}

/// A tracking configuration or a supplied observation layout.
pub trait ObservationLayoutSource {
    fn observation_layout(&self) -> ObservationLayout<'_>;
}

impl ObservationLayoutSource for ObservationLayout<'_> {
    fn observation_layout(&self) -> ObservationLayout<'_> {
        *self
    }
}

#[derive(Clone, Copy, Debug)]
pub enum DisplacementObservation {
    /// Cumulative travel of a tracking wheel along its mounted projection.
    ProjectedWheel(Length),
    /// Cumulative left and right drive wheel travel.
    Differential([Option<Length>; 2]),
}

#[derive(Clone, Copy, Debug)]
pub enum HeadingObservation {
    /// Clockwise heading from a sensor's zero, as reported by VEX IMUs.
    Compass(Angle),
    /// Counterclockwise heading from a sensor's zero.
    Counterclockwise(Angle),
}

/// Cumulative or instantaneous observations. Vector components are in SI units.
#[derive(Clone, Copy, Debug)]
pub enum Measurement {
    Displacement(DisplacementObservation),
    Heading(HeadingObservation),
    /// Angular rate in radians per second around chassis axes.
    Rotation(DVec3),
    /// Linear velocity in metres per second along chassis axes.
    Velocity(DVec3),
    /// Acceleration in metres per second squared along chassis axes.
    Acceleration(DVec3),
    Attitude(Orientation),
    Range(RangeObservation),
    AbsolutePose(PoseObservation),
}

/// A measurement tagged with its source index and timestamp on the tracking clock.
#[derive(Clone, Copy, Debug)]
pub struct Observation {
    pub source: usize,
    pub time: Duration,
    pub measurement: Measurement,
}

/// Orientation read once for a control tick. Heading follows the IMU's
/// clockwise convention, while roll and pitch follow VEX body axes.
#[derive(Debug, Clone, Copy)]
pub struct Orientation {
    pub port: u8,
    pub heading: Option<Angle>,
    pub pitch: Option<Angle>,
    pub roll: Option<Angle>,
    pub yaw: Option<Angle>,
}
