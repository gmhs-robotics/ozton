//! One timestamped localization pipeline for a robot's motion and diagnostics.

use std::{borrow::Cow, time::Duration};

use glam::DVec2;
use ozton_math::{
    geometry::{BodyDelta, Pose, wrap_heading},
    localization::{
        observation::{TracksForwardTravel, TracksHeading, TracksPosition, TracksVelocity},
        range::Surface,
    },
    path::clearance::{WallContact, WallContactConstraint},
    uom::si::f64::{Angle, Length, Time},
};

mod estimate;
mod history;
mod ranges;
mod reset;
mod velocity;
pub use estimate::{Ekf, EkfConfig, Estimator, Filter, Mcl, Observations, Odometry, PoseEstimator};
use history::PoseHistory;
pub use ozton_math::localization::observation::{
    MAX_RANGES, RangeObservation, RangeRoles, RangeSensorConfig,
};
pub use ranges::RangeReport;
use ranges::{RangeMasks, RangeTick, inspect};
pub use reset::DsrConfig;
use reset::{ResetResult, ResetTick, ResetWindow};
use velocity::VelocityEstimator;
pub use velocity::{MotionObservations, VelocityConfig};

mod types;
pub use types::{Config, Correction, DistanceReset, Fault, PoseTrust, Snapshot, Update};
mod initialization;
mod registration;
mod update;
/// Composes independent sensors without observing the same packet twice.
pub struct Localizer<'a, E = Filter> {
    config: Config,
    map: Cow<'a, [Surface]>,
    sensors: Cow<'a, [RangeSensorConfig]>,
    filter: E,
    pose: Pose,
    odometry: Pose,
    filter_pose: Pose,
    previous: Option<Snapshot>,
    history: PoseHistory,
    range_times: [Option<Duration>; MAX_RANGES],
    forward_travel: f64,
    velocity: VelocityEstimator,
    forward_velocity: f64,
    angular_velocity: f64,
    reset: Option<ResetWindow>,
    dsr_config: DsrConfig,

    trust: PoseTrust,
    corrections_enabled: bool,
    contact: Option<WallContactConstraint>,
    range_masks: RangeMasks,
    filter_ranges: u8,
}

impl<'a, E: PoseEstimator> Localizer<'a, E> {
    /// Change DSR collection requirements and discard any in-flight collection.
    pub fn set_dsr_config(&mut self, config: DsrConfig) -> bool {
        if !config.valid() {
            return false;
        }
        self.dsr_config = config;
        self.reset = None;
        true
    }

    pub fn dsr_config(&self) -> DsrConfig {
        self.dsr_config
    }

    /// Whether an eligible mapped sensor is available for these roles.
    pub(crate) fn has_mapped_ranges(&self, roles: RangeRoles) -> bool {
        self.range_masks.for_roles(roles) != 0
    }

    /// Skip automatic range inspection during differential dead reckoning.
    /// Explicit resets still use their own independently compiled role.
    pub(crate) fn disable_range_inspection(&mut self) {
        self.filter_ranges = 0;
    }

    /// Covariance of the published position, if the active estimator provides it.
    pub fn position_covariance(&self) -> Option<glam::DMat2> {
        if self.config.shadow || !self.corrections_enabled {
            return None;
        }
        self.filter.position_covariance()
    }

    /// Model standard deviations in chassis-right, forward and yaw order (SI).
    pub fn velocity_uncertainty(&self) -> [f64; 3] {
        self.velocity.standard_deviation()
    }

    /// Configure the shared velocity estimator and reset its covariance.
    pub fn set_velocity_config(&mut self, config: VelocityConfig) -> bool {
        self.velocity.set_config(config)
    }

    /// Initial or currently selected pose estimator.
    pub fn estimator(&self) -> Estimator {
        self.config.estimator
    }

    pub fn pose_trust(&self) -> PoseTrust {
        self.trust
    }

    /// Keep live odometry while suspending external observations and filter work.
    /// Driver control can use this to bound tracking cost. Re-enabling corrections
    /// re-seeds the filter at the current pose without restoring lost pose trust.
    pub fn set_corrections_enabled(&mut self, enabled: bool) {
        if self.corrections_enabled != enabled {
            self.reset = None;
            self.filter_pose = self.pose;
            if enabled {
                self.filter.reset(self.pose);
                self.filter.set_contact_constraint(self.contact);
            }
            self.corrections_enabled = enabled;
        }
    }

    /// Explicitly register a surveyed pose with set_pose after an outage.
    pub fn invalidate_pose(&mut self) {
        self.trust = PoseTrust::NeedsRelocalization;
        self.release_wall_contact();
        self.previous = None;
        self.history.clear();
        self.reset = None;
        self.velocity.reset();
        self.forward_velocity = 0.0;
        self.angular_velocity = 0.0;
    }

    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Whether range corrections are currently enabled by the tracking policy.
    pub fn corrections_enabled(&self) -> bool {
        self.corrections_enabled
    }

    pub fn estimator_name(&self) -> &'static str {
        self.filter.name(self.config.shadow)
    }

    pub fn range_max_age(&self, index: usize) -> Option<Time> {
        self.sensors.get(index).map(|sensor| sensor.gate.max_age)
    }

    pub fn range_count(&self) -> usize {
        self.sensors.len()
    }

    pub fn range_config(&self, index: usize) -> Option<RangeSensorConfig> {
        self.sensors.get(index).copied()
    }
}
impl Localizer<'_> {
    /// Replace the optical geometry using the original, uncompiled sensor mounts.
    /// A successful change invalidates pose trust and all old-map filter state.
    pub(crate) fn replace_map(&mut self, map: Vec<Surface>, mounts: &[RangeSensorConfig]) -> bool {
        if map.len() > u128::BITS as usize
            || mounts.len() != self.sensors.len()
            || map.iter().any(|surface| !surface.is_valid())
            || mounts.iter().any(|sensor| !sensor.valid(&map))
        {
            return false;
        }
        let sensors: Vec<_> = mounts
            .iter()
            .map(|sensor| sensor.with_visible_surfaces(&map))
            .collect();
        let masks = RangeMasks::new(&sensors);
        let Some(filter) = Filter::new(self.pose, self.config.estimator) else {
            return false;
        };
        let roles = filter.range_roles();
        let ranges = masks.for_roles(roles);
        if (self.filter_ranges != 0 && ranges == 0)
            || (self.range_masks.reset() != 0 && masks.reset() == 0)
        {
            return false;
        }
        self.invalidate_pose();
        self.map = Cow::Owned(map);
        self.sensors = Cow::Owned(sensors);
        self.range_masks = masks;
        self.filter_ranges = if matches!(self.config.estimator, Estimator::Odometry) {
            0
        } else {
            ranges
        };
        self.filter = filter;
        self.filter_pose = self.pose;
        self.range_times = [None; MAX_RANGES];
        true
    }

    /// Switch estimator without changing the sensor model or claiming pose recovery.
    pub fn set_estimator(&mut self, estimator: Estimator, shadow: bool) -> bool {
        let Some(mut filter) = Filter::new(self.pose, estimator) else {
            return false;
        };
        self.filter_ranges = self.range_masks.for_roles(filter.range_roles());
        filter.set_contact_constraint(self.contact);
        self.filter = filter;
        self.filter_pose = self.pose;
        self.config.estimator = estimator;
        self.config.shadow = shadow;
        self.reset = None;
        true
    }
}

impl<E: PoseEstimator> TracksPosition for Localizer<'_, E> {
    fn position(&self) -> DVec2 {
        self.pose.position
    }
}
impl<E: PoseEstimator> TracksHeading for Localizer<'_, E> {
    fn heading(&self) -> Angle {
        self.pose.heading
    }
}
impl<E: PoseEstimator> TracksForwardTravel for Localizer<'_, E> {
    fn forward_travel(&self) -> f64 {
        self.forward_travel
    }
}
impl<E: PoseEstimator> TracksVelocity for Localizer<'_, E> {
    fn linear_velocity(&self) -> f64 {
        self.forward_velocity
    }
    fn angular_velocity(&self) -> f64 {
        self.angular_velocity
    }
}
