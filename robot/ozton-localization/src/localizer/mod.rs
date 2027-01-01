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
mod history {
    //! Bounded odometry history for acquisition-time range alignment.
    use std::{collections::VecDeque, time::Duration};

    use ozton_math::geometry::{Pose, wrap_heading};

    const HISTORY_CAPACITY: usize = 128;
    const HISTORY_AGE: Duration = Duration::from_millis(500);

    /// Store only uncorrected odometry so a map correction cannot be mistaken
    /// for physical travel between the measurement and current filter state.
    pub(super) struct PoseHistory {
        samples: VecDeque<(Duration, Pose)>,
    }

    impl Default for PoseHistory {
        fn default() -> Self {
            Self {
                samples: VecDeque::with_capacity(HISTORY_CAPACITY),
            }
        }
    }

    impl PoseHistory {
        pub(super) fn clear(&mut self) {
            self.samples.clear();
        }

        pub(super) fn record(&mut self, time: Duration, pose: Pose) {
            while self.samples.len() >= HISTORY_CAPACITY
                || self
                    .samples
                    .front()
                    .is_some_and(|&(old, _)| time.saturating_sub(old) > HISTORY_AGE)
            {
                self.samples.pop_front();
            }
            self.samples.push_back((time, pose));
        }

        pub(super) fn at(&self, time: Duration) -> Option<Pose> {
            let &(first, _) = self.samples.front()?;
            let &(last, _) = self.samples.back()?;
            if time < first || time > last {
                return None;
            }
            let upper = self.samples.partition_point(|&(stamp, _)| stamp < time);
            let &(after, pose) = self.samples.get(upper)?;
            if after == time {
                return Some(pose);
            }
            let &(before, prior) = self.samples.get(upper.checked_sub(1)?)?;
            let elapsed = time.checked_sub(before)?;
            let interval = after.checked_sub(before)?;
            let fraction = elapsed.div_duration_f64(interval);
            Some(prior.interpolate(pose, fraction))
        }

        /// Express the physical sensor pose at acquisition in today's chassis
        /// frame. Raycasting this virtual mount at a current particle is equivalent
        /// to moving that particle backward by the measured relative odometry.
        pub(super) fn sensor_mount(
            &self,
            time: Duration,
            current: Pose,
            mount: Pose,
        ) -> Option<Pose> {
            let past = self.at(time)?;
            if past == current {
                return Some(Pose::new(mount.position, wrap_heading(mount.heading)));
            }
            Some(Pose::new(
                current.to_local(past.transform_point(mount.position)),
                wrap_heading(past.heading + mount.heading - current.heading),
            ))
        }
    }
}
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

#[cfg(test)]
mod tests;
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
            self.velocity.reset_slip();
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

impl<'a> Localizer<'a> {
    pub fn new(
        config: Config,
        pose: Pose,
        map: &'a [Surface],
        sensors: &'a [RangeSensorConfig],
    ) -> Option<Self> {
        Self::from_parts(config, pose, Cow::Borrowed(map), Cow::Borrowed(sensors))
    }

    /// Builds a localizer that owns its configured geometry and sensor mounts.
    pub fn new_owned(
        config: Config,
        pose: Pose,
        map: Vec<Surface>,
        sensors: Vec<RangeSensorConfig>,
    ) -> Option<Localizer<'static>> {
        Localizer::from_parts(config, pose, Cow::Owned(map), Cow::Owned(sensors))
    }

    fn from_parts(
        config: Config,
        pose: Pose,
        map: Cow<'a, [Surface]>,
        mut sensors: Cow<'a, [RangeSensorConfig]>,
    ) -> Option<Self> {
        if config.maximum_gap.is_zero()
            || !pose.is_finite()
            || map.len() > u128::BITS as usize
            || sensors.len() > MAX_RANGES
            || map.iter().any(|surface| !surface.is_valid())
            || sensors.iter().any(|sensor| !sensor.valid(&map))
        {
            return None;
        }
        // Resolve height eligibility once, including direct Localizer callers.
        for sensor in sensors.to_mut() {
            *sensor = sensor.with_visible_surfaces(&map);
        }
        let range_masks = RangeMasks::new(&sensors);
        let pose = Pose {
            heading: wrap_heading(pose.heading),
            ..pose
        };
        let filter = Filter::new(pose, config.estimator)?;
        let filter_ranges = range_masks.for_roles(filter.range_roles());
        Some(Self {
            config,
            map,
            sensors,
            filter,
            pose,
            odometry: pose,
            filter_pose: pose,
            previous: None,
            history: PoseHistory::default(),
            range_times: [None; MAX_RANGES],
            forward_travel: 0.0,
            velocity: VelocityEstimator::default(),
            forward_velocity: 0.0,
            angular_velocity: 0.0,
            reset: None,
            dsr_config: DsrConfig::default(),

            trust: PoseTrust::Unregistered,
            corrections_enabled: true,
            contact: None,
            range_masks,
            filter_ranges,
        })
    }
}

impl<'a, E: PoseEstimator> Localizer<'a, E> {
    pub fn with_filter<N: PoseEstimator>(self, mut filter: N) -> Localizer<'a, N> {
        filter.reset(self.pose);
        filter.set_contact_constraint(self.contact);
        let filter_ranges = self.range_masks.for_roles(filter.range_roles());
        let Self {
            config,
            map,
            sensors,
            pose,
            odometry,
            previous,
            history,
            range_times,
            forward_travel,
            mut velocity,
            forward_velocity,
            angular_velocity,
            dsr_config,

            trust,
            corrections_enabled,
            contact,
            range_masks,
            ..
        } = self;
        velocity.reset_slip();
        Localizer {
            config,
            map,
            sensors,
            filter,
            pose,
            odometry,
            filter_pose: pose,
            previous,
            history,
            range_times,
            forward_travel,
            velocity,
            forward_velocity,
            angular_velocity,
            reset: None,
            dsr_config,

            trust,
            corrections_enabled,
            contact,
            range_masks,
            filter_ranges,
        }
    }
}

impl<'a, E: PoseEstimator> Localizer<'a, E> {
    /// Applies a known pose, e.g. after verified contact, and rebaselines odometry.
    pub fn set_pose(&mut self, pose: Pose) -> bool {
        if !pose.is_finite() {
            return false;
        }
        let pose = Pose {
            heading: wrap_heading(pose.heading),
            ..pose
        };
        self.trust = PoseTrust::Trusted;
        self.contact = None;
        self.pose = pose;
        self.odometry = pose;
        self.filter_pose = pose;
        self.filter.reset(pose);
        self.previous = None;
        self.history.clear();
        self.velocity.reset();
        self.forward_velocity = 0.0;
        self.angular_velocity = 0.0;
        self.reset = None;
        true
    }

    /// Register a verified flush-contact pose and condition the estimator's
    /// initial uncertainty. This is a physical observation, not a range-map
    /// exclusion or a permanent reduction of process noise.
    pub fn set_pose_at_contact(&mut self, pose: Pose, contact: WallContactConstraint) -> bool {
        if !self.set_pose(pose) {
            return false;
        }
        self.contact = Some(contact);
        self.filter.reset_at_contact(self.pose, contact);
        true
    }

    pub fn wall_contact(&self) -> Option<WallContact> {
        self.contact.map(WallContactConstraint::wall)
    }

    pub fn release_wall_contact(&mut self) {
        self.contact = None;
        self.filter.set_contact_constraint(None);
    }

    /// Attempt an immediate geometric DSR on the next fresh sample.
    pub fn request_distance_reset(&mut self) {
        if self.corrections_enabled && self.range_masks.reset() != 0 {
            self.reset.get_or_insert_with(ResetWindow::default);
        }
    }

    /// Request one or two independently observed translation axes. Requiring two
    /// waits for both, instead of publishing an earlier one-axis partial reset.
    /// A repeated ordinary reset request does not weaken this requirement.
    /// Rejected collections retry at rest until accepted or explicitly canceled;
    /// the caller must enforce a timeout, as the autonomous runner does.
    pub fn request_distance_reset_axes(&mut self, minimum_axes: u8) -> bool {
        if !self.corrections_enabled
            || self.range_masks.reset() == 0
            || !(1..=2).contains(&minimum_axes)
        {
            return false;
        }
        self.reset
            .get_or_insert_with(|| ResetWindow::new(minimum_axes))
            .require_axes(minimum_axes);
        true
    }

    /// Cancel a pending reset, e.g. after an optional DSR times out.
    pub fn cancel_distance_reset(&mut self) {
        self.reset = None;
    }
}
