use super::*;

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
            velocity,
            forward_velocity,
            angular_velocity,
            dsr_config,

            trust,
            corrections_enabled,
            contact,
            range_masks,
            ..
        } = self;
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
