//! Sources that measure relative travel from wheels.

use ozton_math::uom::si::f64::{Length, Velocity};

/// Continuous group travel and velocity from all available motors.
#[derive(Clone, Copy, Debug)]
pub struct WheelFeedback {
    pub position: Length,
    pub velocity: Velocity,
}

/// Calibrated cumulative drive-wheel travel in left, right order, positive forward.
pub trait DriveEncoders {
    /// Return the calibrated track width. Only configured drives implement this trait.
    fn track_width(&self) -> Length;

    /// Sample both sides once. An unavailable side returns `None`.
    fn tracking_positions(&mut self) -> [Option<Length>; 2];
}

pub mod consensus {
    //! Continuous side odometry from all drive motors, with reconnect baselines.

    use ozton_math::uom::si::{f64::Velocity, velocity::meter_per_second};

    use super::WheelFeedback;

    pub const MAX_SIDE_MOTORS: usize = 16;

    /// Integrates median wheel travel, never averages unrelated accumulated zeros.
    /// One missing/rejoining encoder cannot jump the side position. Majority disagreement
    /// returns unavailable feedback so the localizer can latch loss of pose trust.
    #[derive(Debug)]
    pub struct EncoderConsensus {
        previous: [Option<f64>; MAX_SIDE_MOTORS],
        position: f64,
    }
    impl Default for EncoderConsensus {
        fn default() -> Self {
            Self {
                previous: [None; MAX_SIDE_MOTORS],
                position: 0.0,
            }
        }
    }
    impl EncoderConsensus {
        pub fn sample(&mut self, samples: &[Option<WheelFeedback>]) -> Option<WheelFeedback> {
            if samples.len() > MAX_SIDE_MOTORS {
                return None;
            }
            let mut deltas = [0.0; MAX_SIDE_MOTORS];
            let mut speeds = [0.0; MAX_SIDE_MOTORS];
            let had_baseline = self.previous.iter().any(Option::is_some);
            let mut count = 0;
            let mut velocity_count = 0;
            for (index, sample) in samples.iter().enumerate() {
                let valid =
                    sample.filter(|s| s.position.value.is_finite() && s.velocity.value.is_finite());
                if let Some(sample) = valid {
                    speeds[velocity_count] = sample.velocity.value;
                    velocity_count += 1;
                    if let Some(last) = self.previous[index] {
                        let delta = sample.position.value - last;
                        if delta.is_finite() {
                            deltas[count] = delta;
                            count += 1;
                        }
                    }
                }
                self.previous[index] = valid.map(|s| s.position.value);
            }
            if velocity_count == 0 || (had_baseline && count == 0) {
                return None;
            }
            speeds[..velocity_count].sort_unstable_by(f64::total_cmp);
            let velocity = median(&speeds[..velocity_count]);
            if count > 0 {
                deltas[..count].sort_unstable_by(f64::total_cmp);
                let delta = median(&deltas[..count]);
                let tolerance = 0.005 + 0.3 * delta.abs();
                let agrees = deltas[..count]
                    .iter()
                    .filter(|v| (**v - delta).abs() <= tolerance)
                    .count();
                if agrees * 2 <= count {
                    return None;
                }
                self.position += delta;
            }
            Some(WheelFeedback {
                position: ozton_math::qty!((self.position) m),
                velocity: Velocity::new::<meter_per_second>(velocity),
            })
        }
    }
    fn median(values: &[f64]) -> f64 {
        let middle = values.len() / 2;
        if values.len() % 2 == 0 {
            (values[middle - 1] + values[middle]) * 0.5
        } else {
            values[middle]
        }
    }
}
#[cfg(feature = "vex")]
pub mod differential;
#[cfg(feature = "vex")]
mod gearing;
#[cfg(feature = "vex")]
mod motors;
#[cfg(all(feature = "vex", feature = "logging"))]
pub(crate) use motors::command_targets;
#[cfg(feature = "vex")]
pub use motors::{SharedMotors, register_motor_group};
mod projection {
    //! Odometry from mounted tracking wheels and optional differential drive encoders.

    use glam::DVec3;
    use ozton_math::{
        geometry::direction,
        uom::si::f64::{Angle, Length},
    };

    use crate::{
        ReadPosition, mount::Vec3, odometric::wheel::TrackingWheel, sampling::WheelSource,
    };

    /// A tracking wheel at a surveyed position. Positive travel follows its bearing,
    /// measured counterclockwise from robot forward.
    pub struct MountedWheel<W> {
        source: W,
        projection: DVec3,
    }

    impl<S: ReadPosition> MountedWheel<TrackingWheel<S>> {
        /// Mount the rotary tracking wheel at a surveyed XYZ position and heading.
        pub fn at_mount(
            sensor: S,
            diameter: Length,
            gearing: Option<f64>,
            (position, bearing): (Vec3<Length>, Angle),
        ) -> Self {
            Self::from_rotary(sensor, diameter, gearing, bearing, position)
        }

        /// Construct from a `Mounted<S>` produced by `#[ozton::main]`.
        pub fn mounted(mounted: crate::Mounted<S>, diameter: Length, gearing: Option<f64>) -> Self {
            Self::at_mount(mounted.device, diameter, gearing, mounted.mount)
        }

        /// Mount a rotary encoder on a tracking wheel. Gearing is wheel turns
        /// per encoder turn. Pass `None` for a direct drive.
        pub fn from_rotary(
            sensor: S,
            diameter: Length,
            gearing: Option<f64>,
            bearing: Angle,
            position: Vec3<Length>,
        ) -> Self {
            Self::new(
                TrackingWheel::new(sensor, diameter, Length::default(), gearing),
                position,
                bearing,
            )
        }
    }

    impl<W: WheelSource> MountedWheel<W> {
        /// Use the right and forward coordinates relative to the tracked origin.
        /// The vertical coordinate does not affect planar odometry.
        pub fn new(source: W, position: Vec3<Length>, bearing: Angle) -> Self {
            let axis = direction(bearing);
            let rotation = axis.y * position.right.value - axis.x * position.forward.value;
            Self {
                source,
                projection: axis.extend(rotation),
            }
        }

        /// Geometry of the sensor observation in the chassis frame.
        pub fn projection(&self) -> DVec3 {
            self.projection
        }

        pub fn is_valid(&self) -> bool {
            self.projection.is_finite() && self.source.valid()
        }

        /// Read cumulative travel. The localization stage computes motion between samples.
        pub fn sample(&self) -> Option<Length> {
            self.source.read_travel()
        }
    }
}
pub mod wheel {
    use core::f64::consts::PI;

    use ozton_math::uom::si::f64::Length;

    pub use super::projection::MountedWheel;
    use crate::ReadPosition;

    /// A wheel attached to a rotary sensor for position tracking.
    #[derive(Debug, Clone, PartialEq)]
    pub struct TrackingWheel<T: ReadPosition> {
        /// Rotary sensor for measuring the wheel's travel.
        pub sensor: T,

        /// Diameter of the wheel.
        pub wheel_diameter: Length,

        /// Signed offset from the drivetrain's center of rotation.
        ///
        /// For a forward wheel, this is X right from The Origin. For a sideways wheel,
        /// this is Y forward from The Origin. Forward travel is +Y; sideways travel is +X.
        /// Heading is CCW from +Y. Both tracking implementations use these conventions.
        pub offset: Length,

        /// External gearing of the wheel.
        ///
        /// Used as a multiplier when determining wheel travel.
        pub gearing: Option<f64>,
    }

    impl<T: ReadPosition> TrackingWheel<T> {
        /// Creates a new tracking wheel with the given parameters.
        ///
        /// # Parameters
        ///
        /// * `sensor` - The rotary sensor to read wheel rotation from.
        /// * `wheel_diameter` - The diameter of the wheel in linear units.
        /// * `offset` - Distance from wheel to robot's center of rotation.
        /// * `gearing` - Optional gear ratio between sensor and wheel (use None for 1:1 if ungeared).
        pub const fn new(
            sensor: T,
            wheel_diameter: Length,
            offset: Length,
            gearing: Option<f64>,
        ) -> Self {
            Self {
                sensor,
                wheel_diameter,
                offset,
                gearing,
            }
        }

        /// Calculates the total linear distance traveled by this wheel.
        ///
        /// This method uses the wheel's diameter and gear ratio to convert
        /// sensor rotations into linear distance traveled.
        ///
        /// # Errors
        ///
        /// Returns an error if [`ReadPosition::position`] fails.
        pub fn travel(&self) -> Result<Length, T::Error> {
            let wheel_circumference = self.wheel_diameter * PI;

            Ok((self.sensor.position()?.value / core::f64::consts::TAU)
                * self.gearing.unwrap_or(1.0)
                * wheel_circumference)
        }
    }

    impl<T: ReadPosition> crate::sampling::WheelSource for TrackingWheel<T> {
        fn read_travel(&self) -> Option<Length> {
            self.travel().ok().filter(|travel| travel.value.is_finite())
        }

        fn valid(&self) -> bool {
            self.wheel_diameter.value.is_finite()
                && self.wheel_diameter.value > 0.0
                && self
                    .gearing
                    .is_none_or(|ratio| ratio.is_finite() && ratio > 0.0)
        }
    }

    impl<W: crate::sampling::WheelSource> crate::TrackingSource for MountedWheel<W> {
        fn initialize(&mut self) -> crate::SourceInitialization<'_> {
            if self.is_valid() {
                None
            } else {
                Some(Box::pin(async {
                    Err(crate::sampling::TrackingBuildError::WheelGeometry)
                }))
            }
        }

        fn sample(&mut self, sink: &mut crate::MeasurementSink<'_>) {
            if let Some(travel) = MountedWheel::sample(self) {
                sink.push(crate::Measurement::Displacement(
                    crate::DisplacementObservation::ProjectedWheel(travel),
                ));
            }
        }

        fn wheel_projection(&self) -> Option<glam::DVec3> {
            Some(self.projection())
        }
    }
}

#[cfg(feature = "vex")]
pub use differential::DifferentialTracking;
#[cfg(feature = "vex")]
pub use gearing::{DriveConfigError, WheelGearing, Wheels, positive};
