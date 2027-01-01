//! Estimator inputs and dispatch for applications that switch algorithms at runtime.

use ozton_math::{
    geometry::{BodyDelta, Pose},
    localization::{
        mcl::ParticleConfig,
        range::{Constraint, Surface},
    },
    path::clearance::WallContactConstraint,
};

use super::{MAX_RANGES, RangeReport, RangeRoles, RangeSensorConfig};

mod ekf;
mod mcl;
pub use ekf::{Ekf, EkfConfig};
pub use mcl::Mcl;

#[derive(Debug, Clone, Copy)]
pub enum Estimator {
    Odometry,
    Ekf(EkfConfig),
    Mcl(ParticleConfig),
}

impl From<ParticleConfig> for Estimator {
    fn from(config: ParticleConfig) -> Self {
        Self::Mcl(config)
    }
}

impl From<EkfConfig> for Estimator {
    fn from(config: EkfConfig) -> Self {
        Self::Ekf(config)
    }
}

/// Inputs shared by estimators after timestamp and range association checks.
pub struct Observations<'a> {
    pub predicted: Pose,
    pub fixes: &'a [ozton_math::localization::observation::PoseObservation],
    pub sensors: &'a [RangeSensorConfig],
    pub reports: &'a [Option<RangeReport>; MAX_RANGES],
    pub map: &'a [Surface],
}

impl<'a> Observations<'a> {
    fn associated_measurements(
        &self,
        max_residual: Option<f64>,
    ) -> impl Iterator<Item = (&'a RangeSensorConfig, Constraint, f64)> + Clone {
        self.sensors
            .iter()
            .zip(self.reports)
            .filter_map(move |(sensor, report)| {
                let report = report.as_ref()?;
                let constraint = report.constraint.ok()?;
                if max_residual.is_some_and(|limit| constraint.residual.abs() > limit) {
                    return None;
                }
                Some((sensor, constraint, report.calibrated_distance?.value))
            })
    }

    fn measurements(
        &self,
        max_residual: Option<f64>,
    ) -> impl Iterator<Item = (&'a RangeSensorConfig, Constraint, f64)> + Clone {
        let measurements = self.associated_measurements(max_residual);
        let mut buffer = [(Constraint::default(), 0.0); MAX_RANGES];
        let mut count = 0;
        for (sensor, constraint, distance) in measurements.clone().take(MAX_RANGES) {
            buffer[count] = (constraint, sensor.constraint_sigma(constraint, distance));
            count += 1;
        }
        let mask = ozton_math::localization::range::fit_consensus(&buffer[..count])
            .map_or(0, |fit| fit.mask);
        measurements
            .enumerate()
            .filter_map(move |(index, measurement)| {
                (index < MAX_RANGES && mask & (1 << index) != 0).then_some(measurement)
            })
    }
}

/// An independent pose correction algorithm. The localizer handles sensor timing.
pub trait PoseEstimator {
    fn name(&self, shadow: bool) -> &'static str;
    fn corrects_pose(&self) -> bool {
        true
    }
    /// Configured range roles consumed by this algorithm.
    fn range_roles(&self) -> RangeRoles {
        RangeRoles::FILTERS
    }
    /// XY covariance in field coordinates, if this estimator tracks uncertainty.
    fn position_covariance(&self) -> Option<glam::DMat2> {
        None
    }
    fn reset(&mut self, pose: Pose);
    /// Condition a surveyed flush-contact prior; custom estimators may retain
    /// their conservative ordinary prior if they do not model contact.
    fn reset_at_contact(&mut self, pose: Pose, contact: WallContactConstraint) {
        self.reset(pose);
        self.set_contact_constraint(Some(contact));
    }
    fn set_contact_constraint(&mut self, _contact: Option<WallContactConstraint>) {}
    fn predict(&mut self, delta: BodyDelta, seconds: f64) -> bool;
    /// Cumulative error in signed encoder travel, relative to the last reset.
    fn travel_error(&self) -> f64 {
        0.0
    }
    fn predict_with_travel(&mut self, delta: BodyDelta, seconds: f64, _variance: f64) -> bool {
        self.predict(delta, seconds)
    }
    fn observe(&mut self, observations: Observations<'_>) -> Option<Pose>;
}

/// Wheel and heading dead reckoning with no automatic correction.
#[derive(Debug, Default, Clone, Copy)]
pub struct Odometry;

impl PoseEstimator for Odometry {
    fn name(&self, _: bool) -> &'static str {
        "Odometry"
    }
    fn corrects_pose(&self) -> bool {
        false
    }
    fn reset(&mut self, _: Pose) {}
    fn predict(&mut self, _: BodyDelta, _: f64) -> bool {
        true
    }
    fn observe(&mut self, _: Observations<'_>) -> Option<Pose> {
        None
    }
}

/// Runtime selection for applications whose routes change algorithms after construction.
#[doc(hidden)]
#[allow(
    clippy::large_enum_variant,
    reason = "Keep existing estimator variants inline without allocating on a mode switch"
)]
pub enum Filter {
    Odometry(Odometry),
    Ekf(Ekf),
    Mcl(Mcl),
}

impl Filter {
    pub(super) fn new(pose: Pose, estimator: Estimator) -> Option<Self> {
        match estimator {
            Estimator::Odometry => Some(Self::Odometry(Odometry)),
            Estimator::Ekf(config) => Ekf::new(pose, config).map(Self::Ekf),
            Estimator::Mcl(config) => Mcl::new(pose, config).map(Self::Mcl),
        }
    }
}

macro_rules! dispatch {
    ($self:expr, $method:ident($($arg:expr),*)) => {
        match $self {
            Filter::Odometry(inner) => inner.$method($($arg),*),
            Filter::Ekf(inner) => inner.$method($($arg),*),
            Filter::Mcl(inner) => inner.$method($($arg),*),
        }
    };
}

impl PoseEstimator for Filter {
    fn name(&self, shadow: bool) -> &'static str {
        dispatch!(self, name(shadow))
    }
    fn corrects_pose(&self) -> bool {
        !matches!(self, Self::Odometry(_))
    }
    fn range_roles(&self) -> RangeRoles {
        dispatch!(self, range_roles())
    }
    fn position_covariance(&self) -> Option<glam::DMat2> {
        dispatch!(self, position_covariance())
    }
    fn reset(&mut self, pose: Pose) {
        dispatch!(self, reset(pose));
    }
    fn reset_at_contact(&mut self, pose: Pose, contact: WallContactConstraint) {
        dispatch!(self, reset_at_contact(pose, contact));
    }
    fn set_contact_constraint(&mut self, contact: Option<WallContactConstraint>) {
        dispatch!(self, set_contact_constraint(contact));
    }
    fn predict(&mut self, delta: BodyDelta, seconds: f64) -> bool {
        dispatch!(self, predict(delta, seconds))
    }
    fn travel_error(&self) -> f64 {
        dispatch!(self, travel_error())
    }
    fn predict_with_travel(&mut self, delta: BodyDelta, seconds: f64, variance: f64) -> bool {
        dispatch!(self, predict_with_travel(delta, seconds, variance))
    }
    fn observe(&mut self, observations: Observations<'_>) -> Option<Pose> {
        dispatch!(self, observe(observations))
    }
}
