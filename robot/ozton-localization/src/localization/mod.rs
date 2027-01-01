//! Convert timestamped tracking observations into robot pose and motion.
use std::{cell::RefCell, rc::Rc, time::Duration};

#[cfg(feature = "logging")]
use ozton_diagnostics::log_event;
use ozton_diagnostics::log_row;
use ozton_math::{
    geometry::{DVec2, Pose},
    localization::observation::{
        MAX_RANGES, SensorSample, TracksForwardTravel, TracksHeading, TracksPosition,
        TracksVelocity,
    },
    path::clearance::{Footprint, WallContact, WallContactConstraint},
    uom::si::{
        angular_velocity::radian_per_second,
        f64::{Angle, AngularVelocity, Length, Velocity},
        velocity::meter_per_second,
    },
};
pub use wheel_odometry::DriveWheels as DriveEncoderUse;
use wheel_odometry::WheelOdometry;
pub(crate) mod wheel_odometry;

use crate::{
    Feedback, RangeFeedback,
    field::{Boundary, FieldBoundary, SurfaceMap},
    localizer::{DistanceReset, Estimator, Fault, Localizer, PoseTrust},
};

mod builder;
mod observations {
    use ozton_math::{
        geometry::compass_heading,
        localization::observation::{
            DisplacementObservation, HeadingObservation, MAX_RANGES, Measurement,
            ObservationLayout, PoseObservation, RangeObservation, SensorSample,
        },
        uom::si::f64::Length,
    };

    use crate::{MotionObservations, Snapshot};

    pub(super) struct Observations {
        wheel_sources: Vec<usize>,
        range_sources: Vec<usize>,
        wheel_travel: Vec<Option<Length>>,
        fixes: Vec<PoseObservation>,
    }

    pub(super) struct Frame<'a> {
        pub snapshot: Snapshot,
        pub wheels: &'a [Option<Length>],
        pub fixes: &'a [PoseObservation],
        pub ranges: [Option<RangeObservation>; MAX_RANGES],
        pub rates: MotionObservations,
    }

    impl Observations {
        pub(super) fn new(layout: ObservationLayout<'_>) -> Self {
            Self {
                wheel_sources: layout.wheels.iter().map(|&(source, _)| source).collect(),
                range_sources: layout.ranges.iter().map(|&(source, _)| source).collect(),
                wheel_travel: vec![None; layout.wheels.len()],
                fixes: Vec::new(),
            }
        }

        pub(super) fn read(&mut self, sample: SensorSample<'_>) -> Frame<'_> {
            let mut snapshot = Snapshot {
                time: sample.time,
                ..Snapshot::default()
            };
            self.wheel_travel.fill(None);
            self.fixes.clear();
            let mut ranges = [None; MAX_RANGES];
            let mut rates = MotionObservations::default();
            let imu_source = sample.observations.iter().find_map(|observation| {
                (observation.time == sample.time
                    && matches!(observation.measurement, Measurement::Heading(_)))
                .then_some(observation.source)
            });
            for observation in sample.observations {
                // Kinematic samples must belong to this tracking frame. Range packets
                // carry their own capture time and are validated by the range gate.
                let current = observation.time == sample.time;
                if !current && !matches!(observation.measurement, Measurement::Range(_)) {
                    continue;
                }
                match observation.measurement {
                    Measurement::AbsolutePose(fix)
                        if fix.time == sample.time
                            && fix.position.is_finite()
                            && fix.heading.is_none_or(|a| a.value.is_finite())
                            && fix.standard_deviation.is_finite()
                            && fix.standard_deviation.min_element() > 0.0 =>
                    {
                        self.fixes.push(fix);
                    }
                    Measurement::Displacement(DisplacementObservation::Differential(positions)) => {
                        snapshot.drive = positions;
                    }
                    Measurement::Displacement(DisplacementObservation::ProjectedWheel(
                        distance,
                    )) => {
                        if let Some(index) = self
                            .wheel_sources
                            .iter()
                            .position(|&source| source == observation.source)
                        {
                            self.wheel_travel[index] = Some(distance);
                        }
                    }
                    Measurement::Heading(heading) if snapshot.imu.is_none() => {
                        let heading = match heading {
                            HeadingObservation::Compass(angle) => compass_heading(angle),
                            HeadingObservation::Counterclockwise(angle) => angle,
                        };
                        snapshot.imu = heading.value.is_finite().then_some(heading);
                    }
                    Measurement::Velocity(velocity) if velocity.is_finite() => {
                        rates.forward_rate = Some(velocity.y);
                    }
                    Measurement::Rotation(rate) if rate.is_finite() => {
                        if Some(observation.source) == imu_source || rates.yaw_rate.is_none() {
                            rates.yaw_rate = Some(rate.z);
                        }
                    }
                    Measurement::Acceleration(acceleration) if acceleration.is_finite() => {
                        rates.acceleration = Some(acceleration.truncate());
                    }
                    Measurement::Range(range) => {
                        if let Some(index) = self
                            .range_sources
                            .iter()
                            .position(|&source| source == observation.source)
                        {
                            ranges[index] = Some(range);
                        }
                    }
                    _ => {}
                }
            }
            Frame {
                snapshot,
                wheels: &self.wheel_travel,
                fixes: &self.fixes,
                ranges,
                rates,
            }
        }
    }
}
#[cfg(feature = "logging")]
mod telemetry;
pub use builder::{LocalizationBuilder, OdometrySettings, RangeRequired};

#[derive(thiserror::Error, Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocalizationError {
    #[error("invalid field geometry or surface map")]
    InvalidFieldConfig,
    #[error("estimator or DSR requires mapped range sensors")]
    MissingRangeSensors,
    #[error("invalid localization estimator config")]
    InvalidEstimatorConfig,
    #[error("pose coordinates or heading must be finite")]
    InvalidPose,
    #[error("localization is not active (call set_pose before motion)")]
    Unlocalized,
    #[error("invalid flush-wall contact constraint")]
    InvalidContactWall,
}

struct LocalizationInner<B> {
    localizer: Localizer<'static>,
    boundary: B,
    active: bool,
    range_mounts: Vec<crate::RangeSensorConfig>,
    wheels: WheelOdometry,
    observations: observations::Observations,
    drive: Option<DriveEncoderUse>,
    use_imu: bool,
    occluded: u8,
    last_reset: DistanceReset,
    feedback: Result<Option<Feedback>, Fault>,
    #[cfg(feature = "logging")]
    fault: Option<Fault>,
    #[cfg(feature = "logging")]
    telemetry: telemetry::Telemetry,
}

/// Shared estimator, initially active at field center with an untrusted pose.
pub struct Localization<B = ()> {
    inner: Rc<RefCell<LocalizationInner<B>>>,
}

impl<B> Clone for Localization<B> {
    fn clone(&self) -> Self {
        Self {
            inner: Rc::clone(&self.inner),
        }
    }
}

impl Localization {
    pub fn builder() -> LocalizationBuilder {
        LocalizationBuilder::new()
    }
}

impl Localization<FieldBoundary> {
    /// Select the field map and contact perimeter without replacing the shared handle.
    pub fn set_field(&self, field: &impl ozton_game::Field) -> Result<(), LocalizationError> {
        let map = field
            .surface_map()
            .ok_or(LocalizationError::InvalidFieldConfig)?;
        let boundary = field
            .contact_bounds()
            .ok_or(LocalizationError::InvalidFieldConfig)?;
        self.set_surface_map(map)?;
        self.inner.borrow_mut().boundary = boundary;
        self.pause();
        Ok(())
    }

    pub fn pose_from_corner(&self, footprint: Footprint, offset: DVec2, heading: Angle) -> Pose {
        let (min, _) = footprint.bounds(Pose::new(DVec2::ZERO, heading));
        Pose::new(-self.boundary().half_extents() + offset - min, heading)
    }

    pub fn set_pose_at_contact(
        &self,
        pose: Pose,
        footprint: Footprint,
        wall: WallContact,
        tangential_sigma: Length,
    ) -> Result<(), LocalizationError> {
        let mut inner = self.inner.borrow_mut();
        let Some(contact) = WallContactConstraint::new(
            wall,
            footprint,
            inner.boundary.half_extents(),
            pose,
            tangential_sigma,
        ) else {
            return Err(LocalizationError::InvalidContactWall);
        };
        if !inner.localizer.set_pose_at_contact(pose, contact) {
            return Err(LocalizationError::InvalidPose);
        }
        inner.active = true;
        inner.last_reset = DistanceReset::Idle;
        inner.feedback = Ok(None);
        inner.wheels.observe(&[]);
        inner.log_pose_registration(pose, true);
        Ok(())
    }
}

impl<B: Boundary> Localization<B> {
    pub fn is_active(&self) -> bool {
        self.inner.borrow().active
    }

    pub fn set_surface_map(&self, map: SurfaceMap) -> Result<(), LocalizationError> {
        let mut inner = self.inner.borrow_mut();
        let mounts = inner.range_mounts.clone();
        if !inner.localizer.replace_map(map.faces().collect(), &mounts) {
            return Err(LocalizationError::InvalidFieldConfig);
        }
        inner.last_reset = DistanceReset::Idle;
        inner.feedback = Ok(None);
        inner.wheels.observe(&[]);
        Ok(())
    }

    pub fn boundary(&self) -> B {
        self.inner.borrow().boundary
    }

    pub fn wall_contact(&self) -> Option<WallContact> {
        self.inner.borrow().localizer.wall_contact()
    }

    pub fn release_wall_contact(&self) {
        self.inner.borrow_mut().localizer.release_wall_contact();
    }

    pub fn set_corrections_enabled(&self, enabled: bool) {
        self.inner
            .borrow_mut()
            .localizer
            .set_corrections_enabled(enabled);
    }

    /// Pause estimation and clear pose trust so background tasks burn zero CPU while idle.
    pub fn pause(&self) {
        let mut inner = self.inner.borrow_mut();
        inner.active = false;
        inner.feedback = Ok(None);
        inner.localizer.invalidate_pose();
        inner.wheels.observe(&[]);
        inner.last_reset = DistanceReset::Idle;
    }

    pub fn clear_pose(&self) {
        self.pause();
    }

    /// Current pose estimate, or `None` when localization has not been initialized.
    pub fn pose(&self) -> Option<Pose> {
        let inner = self.inner.borrow();
        if !inner.active {
            return None;
        }
        let pose = inner.localizer.pose();
        pose.is_finite().then_some(pose)
    }

    pub fn pose_trusted(&self) -> bool {
        let inner = self.inner.borrow();
        inner.active && inner.localizer.pose_trust() == PoseTrust::Trusted
    }

    /// Register a known starting pose and activate estimation.
    pub fn set_pose(&self, pose: Pose) -> Result<(), LocalizationError> {
        let mut inner = self.inner.borrow_mut();
        if !inner.localizer.set_pose(pose) {
            return Err(LocalizationError::InvalidPose);
        }
        inner.active = true;
        inner.last_reset = DistanceReset::Idle;
        inner.feedback = Ok(None);
        inner.wheels.observe(&[]);
        inner.log_pose_registration(pose, false);
        Ok(())
    }

    /// Mechanically reset field XY position while preserving the current trusted heading.
    pub fn reset_xy(&self, position: DVec2) -> Result<Pose, LocalizationError> {
        if !position.is_finite() {
            return Err(LocalizationError::InvalidPose);
        }
        let current = self.pose().ok_or(LocalizationError::Unlocalized)?;
        if !self.pose_trusted() {
            return Err(LocalizationError::Unlocalized);
        }
        let updated = Pose::new(position, current.heading);
        self.set_pose(updated)?;
        Ok(updated)
    }

    pub fn set_estimator(&self, estimator: Estimator, shadow: bool) -> bool {
        let mut inner = self.inner.borrow_mut();
        if !inner.localizer.set_estimator(estimator, shadow) {
            return false;
        }
        if matches!(estimator, Estimator::Odometry) {
            inner.localizer.disable_range_inspection();
        }
        log_row!(
            Info,
            "LOCALIZATION_ESTIMATOR",
            "mcl={},shadow={shadow}",
            matches!(estimator, Estimator::Mcl(_))
        );
        true
    }

    pub fn set_dsr_config(&self, config: crate::DsrConfig) -> bool {
        let mut inner = self.inner.borrow_mut();
        if !inner.localizer.set_dsr_config(config) {
            return false;
        }
        inner.last_reset = DistanceReset::Idle;
        true
    }

    pub fn request_distance_reset(&self) {
        let mut inner = self.inner.borrow_mut();
        inner.last_reset = DistanceReset::Idle;
        if let Ok(Some(feedback)) = &mut inner.feedback {
            feedback.reset_accepted = false;
        }
        inner.localizer.request_distance_reset();
    }

    pub fn cancel_distance_reset(&self) {
        self.inner.borrow_mut().localizer.cancel_distance_reset();
    }

    pub fn distance_reset_axes(&self) -> u8 {
        match self.inner.borrow().last_reset {
            DistanceReset::Applied { axes } => axes,
            _ => 0,
        }
    }

    pub fn set_occluded(&self, mask: u8) {
        self.inner.borrow_mut().occluded = mask;
    }

    pub fn occluded(&self) -> u8 {
        self.inner.borrow().occluded
    }

    pub fn uses_drive_encoders(&self) -> bool {
        self.inner.borrow().drive.is_some()
    }

    pub fn position_covariance(&self) -> Option<glam::DMat2> {
        self.inner.borrow().localizer.position_covariance()
    }

    pub fn velocity_uncertainty(&self) -> [f64; 3] {
        self.inner.borrow().localizer.velocity_uncertainty()
    }

    pub fn feedback(&self) -> Result<Option<Feedback>, Fault> {
        self.inner.borrow().feedback
    }

    pub fn update(
        &self,
        sample: SensorSample<'_>,
        track_width: Option<Length>,
    ) -> Result<Option<Feedback>, Fault> {
        let mut inner = self.inner.borrow_mut();
        if !inner.active {
            return Ok(None);
        }
        let result = inner.update_sample(sample, track_width);
        inner.feedback = result;
        result
    }
}

impl<B: Boundary> LocalizationInner<B> {
    fn log_pose_registration(&self, pose: Pose, wall_contact: bool) {
        if !const { ozton_diagnostics::channel_enabled("LOCALIZATION_REGISTER") } {
            return;
        }
        let [width, length] = self
            .boundary
            .bounds()
            .map_or([f64::NAN; 2], |b| [2.0 * b.x, 2.0 * b.y]);
        log_row!(
            Info,
            "LOCALIZATION_REGISTER",
            "width_m={width:.6},length_m={length:.6},start_x_m={:.6},start_y_m={:.6},start_heading_rad={:.6},wall_contact={wall_contact},trusted={}",
            pose.position.x,
            pose.position.y,
            pose.heading.value,
            self.localizer.pose_trust() == PoseTrust::Trusted
        );
    }

    fn update_sample(
        &mut self,
        sample: SensorSample<'_>,
        track_width: Option<Length>,
    ) -> Result<Option<Feedback>, Fault> {
        let tilt = sample.observations.iter().find_map(|observation| {
            if observation.time != sample.time {
                return None;
            }
            match observation.measurement {
                ozton_math::localization::observation::Measurement::Attitude(attitude) => {
                    let [pitch, roll] = [attitude.pitch?, attitude.roll?];
                    (pitch.value.is_finite() && roll.value.is_finite()).then_some([pitch, roll])
                }
                _ => None,
            }
        });
        let observations::Frame {
            snapshot,
            wheels,
            fixes,
            ranges,
            mut rates,
        } = self.observations.read(sample);
        self.wheels.observe(wheels);
        if self.drive.is_none() || self.wheels.has_forward_projection() {
            rates.forward_rate = None;
        }
        if !self.use_imu {
            rates.yaw_rate = None;
            rates.acceleration = None;
        }
        let update = match self.localizer.update_weighted(
            snapshot,
            &ranges,
            fixes,
            rates,
            |before, after, config| {
                self.wheels
                    .delta(before, after, self.drive, track_width, self.use_imu, config)
            },
        ) {
            Ok(update) => {
                #[cfg(feature = "logging")]
                if self.fault.take().is_some() {
                    log_event!(Info, "tracking", "Localization feedback recovered");
                }
                update
            }
            Err(Fault::Initializing) => {
                log_row!(
                    Trace,
                    "TRACKING_UPDATE",
                    "status=initializing,snapshot_ms={}",
                    snapshot.time.as_millis()
                );
                return Ok(None);
            }
            Err(fault) => {
                #[cfg(feature = "logging")]
                if self.fault.replace(fault) != Some(fault) {
                    let reason = match fault {
                        Fault::Initializing => "Waiting for a second tracking observation",
                        Fault::Time => "Tracking timestamp repeated or exceeded maximum gap",
                        Fault::InvalidEstimate => "Estimator produced an invalid pose",
                    };
                    log_event!(
                        Warn,
                        "tracking",
                        "{reason} at sample {} ms",
                        snapshot.time.as_millis()
                    );
                }
                log_row!(
                    Trace,
                    "TRACKING_UPDATE",
                    "status=fault,fault={fault:?},snapshot_ms={}",
                    snapshot.time.as_millis()
                );
                return Err(fault);
            }
        };

        #[cfg(feature = "logging")]
        if telemetry::ENABLED {
            let _span = ozton_diagnostics::profile::Span::new(
                ozton_diagnostics::profile::Stage::LocalizationLog,
            );
            self.telemetry.record(
                &update,
                &self.localizer,
                wheels,
                &ranges,
                self.occluded,
                rates,
            );
        }

        if update.reset != DistanceReset::Idle {
            self.last_reset = update.reset;
        }
        let mut relative_ranges = [None; MAX_RANGES];
        for (index, reading) in ranges.into_iter().enumerate() {
            if let Some(reading) = reading
                && let Some(config) = self.localizer.range_config(index)
                && let Ok(distance) = config.relative_distance(reading, snapshot.time)
            {
                relative_ranges[index] = Some(RangeFeedback {
                    distance,
                    timestamp: reading.timestamp,
                });
            }
        }
        Ok(Some(Feedback {
            time: snapshot.time,
            pose: update.pose,
            tilt,
            forward_travel: ozton_math::qty!((self.localizer.forward_travel()) m),
            forward_velocity: Velocity::new::<meter_per_second>(update.forward_velocity),
            lateral_velocity: Velocity::new::<meter_per_second>(update.lateral_velocity),
            angular_velocity: AngularVelocity::new::<radian_per_second>(update.angular_velocity),
            ranges: relative_ranges,
            reset_accepted: update.distance_reset,
        }))
    }
}

impl<B: Boundary> TracksPosition for Localization<B> {
    fn position(&self) -> glam::DVec2 {
        self.inner.borrow().localizer.position()
    }
}
impl<B: Boundary> TracksHeading for Localization<B> {
    fn heading(&self) -> Angle {
        self.inner.borrow().localizer.heading()
    }
}
impl<B: Boundary> TracksForwardTravel for Localization<B> {
    fn forward_travel(&self) -> f64 {
        self.inner.borrow().localizer.forward_travel()
    }
}
impl<B: Boundary> TracksVelocity for Localization<B> {
    fn linear_velocity(&self) -> f64 {
        self.inner.borrow().localizer.linear_velocity()
    }
    fn angular_velocity(&self) -> f64 {
        self.inner.borrow().localizer.angular_velocity()
    }
}
