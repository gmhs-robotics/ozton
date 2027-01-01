use ozton_math::localization::observation::{ObservationLayout, ObservationLayoutSource};

use super::*;
use crate::{
    Config, DsrConfig, RangeRoles,
    field::{Boundary, Field, FieldBoundary, SurfaceMap},
};

/// Which available observations contribute to the odometry prediction.
#[derive(Clone, Copy)]
pub struct OdometrySettings {
    use_imu: bool,
    drive: Option<DriveEncoderUse>,
    maximum_gap: Duration,
}

impl Default for OdometrySettings {
    fn default() -> Self {
        Self::new()
    }
}

impl OdometrySettings {
    pub const fn new() -> Self {
        Self {
            use_imu: true,
            drive: Some(DriveEncoderUse::ForwardAndHeading),
            maximum_gap: Duration::from_millis(100),
        }
    }

    #[must_use]
    pub const fn with_imu_heading(mut self, enabled: bool) -> Self {
        self.use_imu = enabled;
        self
    }

    #[must_use]
    pub const fn with_drive_encoders(mut self, usage: DriveEncoderUse) -> Self {
        self.drive = Some(usage);
        self
    }

    #[must_use]
    pub const fn without_drive_encoders(mut self) -> Self {
        self.drive = None;
        self
    }

    #[must_use]
    pub const fn with_maximum_gap(mut self, gap: Duration) -> Self {
        self.maximum_gap = gap;
        self
    }
}

/// Builder state requiring usable mapped range observations at startup.
pub struct RangeRequired;

/// Assemble an estimator from the measured tracking layout, without sampling hardware.
#[must_use]
pub struct LocalizationBuilder<B = (), R = ()> {
    map: SurfaceMap,
    boundary: B,
    invalid_field: bool,
    estimator: Option<Estimator>,
    odometry: OdometrySettings,
    dsr: Option<DsrConfig>,
    velocity: crate::VelocityConfig,
    range_requirement: R,
}

impl Default for LocalizationBuilder {
    fn default() -> Self {
        Self {
            map: SurfaceMap::new(),
            boundary: (),
            invalid_field: false,
            estimator: None,
            odometry: OdometrySettings::new(),
            dsr: None,
            velocity: crate::VelocityConfig::default(),
            range_requirement: (),
        }
    }
}

impl LocalizationBuilder {
    pub fn new() -> Self {
        Self::default()
    }
}

impl<B: Boundary, R> LocalizationBuilder<B, R> {
    /// Configure both surface map and contact bounds from a unified `Field` preset.
    pub fn with_field(self, field: &impl Field) -> LocalizationBuilder<FieldBoundary, R> {
        match (field.surface_map(), field.contact_bounds()) {
            (Some(map), Some(boundary)) => LocalizationBuilder {
                map,
                boundary,
                invalid_field: self.invalid_field,
                estimator: self.estimator,
                odometry: self.odometry,
                dsr: self.dsr,
                velocity: self.velocity,
                range_requirement: self.range_requirement,
            },
            _ => LocalizationBuilder {
                map: SurfaceMap::new(),
                boundary: FieldBoundary::UNIT,
                invalid_field: true,
                estimator: self.estimator,
                odometry: self.odometry,
                dsr: self.dsr,
                velocity: self.velocity,
                range_requirement: self.range_requirement,
            },
        }
    }

    pub fn with_surface_map(mut self, map: SurfaceMap) -> Self {
        self.map = map;
        self
    }

    pub fn with_contact_bounds(
        self,
        boundary: FieldBoundary,
    ) -> LocalizationBuilder<FieldBoundary, R> {
        LocalizationBuilder {
            map: self.map,
            boundary,
            invalid_field: self.invalid_field,
            estimator: self.estimator,
            odometry: self.odometry,
            dsr: self.dsr,
            velocity: self.velocity,
            range_requirement: self.range_requirement,
        }
    }

    fn require_ranges(self) -> LocalizationBuilder<B, RangeRequired> {
        LocalizationBuilder {
            map: self.map,
            boundary: self.boundary,
            invalid_field: self.invalid_field,
            estimator: self.estimator,
            odometry: self.odometry,
            dsr: self.dsr,
            velocity: self.velocity,
            range_requirement: RangeRequired,
        }
    }

    pub fn with_estimator(
        mut self,
        estimator: impl Into<Estimator>,
    ) -> LocalizationBuilder<B, RangeRequired> {
        self.estimator = Some(estimator.into());
        self.require_ranges()
    }

    pub fn with_odometry(mut self, odometry: OdometrySettings) -> Self {
        self.odometry = odometry;
        self
    }

    pub fn with_distance_reset(
        mut self,
        config: DsrConfig,
    ) -> LocalizationBuilder<B, RangeRequired> {
        self.dsr = Some(config);
        self.require_ranges()
    }

    pub fn with_velocity_estimator(mut self, config: crate::VelocityConfig) -> Self {
        self.velocity = config;
        self
    }

    fn build_inner(
        self,
        layout: ObservationLayout<'_>,
        require_ranges: bool,
    ) -> Result<Localization<B>, LocalizationError> {
        if self.invalid_field {
            return Err(LocalizationError::InvalidFieldConfig);
        }
        let map: Vec<_> = self.map.faces().collect();
        let mounts: Vec<_> = layout.ranges.iter().map(|&(_, mount)| mount).collect();
        let estimator = self
            .estimator
            .unwrap_or_else(|| Estimator::Ekf(crate::EkfConfig::default()));
        let mut localizer = Localizer::new_owned(
            Config::new(self.odometry.maximum_gap, estimator, false),
            Pose::default(),
            map,
            mounts.clone(),
        )
        .ok_or(LocalizationError::InvalidEstimatorConfig)?;
        if require_ranges && self.estimator.is_some() {
            let roles = match estimator {
                Estimator::Odometry => RangeRoles::ALL,
                Estimator::Ekf(_) => RangeRoles::EKF,
                Estimator::Mcl(_) => RangeRoles::MCL,
            };
            if !localizer.has_mapped_ranges(roles) {
                return Err(LocalizationError::MissingRangeSensors);
            }
        }
        if let Some(dsr) = self.dsr
            && (!localizer.has_mapped_ranges(RangeRoles::DSR) || !localizer.set_dsr_config(dsr))
        {
            return Err(LocalizationError::MissingRangeSensors);
        }
        if !localizer.set_velocity_config(self.velocity) {
            return Err(LocalizationError::InvalidEstimatorConfig);
        }
        if matches!(estimator, Estimator::Odometry) {
            localizer.disable_range_inspection();
        }
        let localization = Localization {
            inner: Rc::new(RefCell::new(LocalizationInner {
                localizer,
                boundary: self.boundary,
                // Run the configured estimator immediately. Only a surveyed
                // registration can establish PoseTrust::Trusted for motion.
                active: true,
                range_mounts: mounts,
                wheels: WheelOdometry::new(layout.wheels.iter().map(|&(_, projection)| projection)),
                observations: super::observations::Observations::new(layout),
                drive: self.odometry.drive,
                use_imu: self.odometry.use_imu,
                occluded: 0,
                last_reset: DistanceReset::Idle,
                feedback: Ok(None),
                #[cfg(feature = "logging")]
                fault: None,
                #[cfg(feature = "logging")]
                telemetry: Default::default(),
            })),
        };
        // Hub uses this frame boundary to display estimates. It does not grant
        // pose trust or reset the estimator like a surveyed set_pose would.
        localization
            .inner
            .borrow()
            .log_pose_registration(Pose::default(), false);
        Ok(localization)
    }
}

impl<B: Boundary> LocalizationBuilder<B> {
    pub fn build(
        self,
        tracking: &impl ObservationLayoutSource,
    ) -> Result<Localization<B>, LocalizationError> {
        self.build_inner(tracking.observation_layout(), false)
    }
}

impl<B: Boundary> LocalizationBuilder<B, RangeRequired> {
    pub fn build(
        self,
        tracking: &impl ObservationLayoutSource,
    ) -> Result<Localization<B>, LocalizationError> {
        self.build_inner(tracking.observation_layout(), true)
    }
}

#[cfg(test)]
mod tests {
    use ozton_math::{
        localization::observation::{DisplacementObservation, Measurement, Observation},
        qty,
    };

    use super::*;

    #[test]
    fn tracking_precedes_registration_and_respects_pause() {
        let loc = Localization::builder()
            .build(&ObservationLayout::default())
            .unwrap();
        assert!(loc.is_active());
        assert!(!loc.pose_trusted());
        for (ms, travel) in [(10, 0.), (20, 0.01)] {
            let time = Duration::from_millis(ms);
            let observations = [Observation {
                time,
                source: 0,
                measurement: Measurement::Displacement(DisplacementObservation::Differential(
                    [Some(qty!((travel) m)); 2],
                )),
            }];
            loc.update(
                SensorSample {
                    time,
                    observations: &observations,
                },
                Some(qty!(300 mm)),
            )
            .unwrap();
        }
        assert!((loc.pose().unwrap().position.y - 0.01).abs() < 1e-8);
        assert!(!loc.pose_trusted());
        loc.pause();
        assert!(!loc.is_active());
        assert!(loc.pose().is_none());
        let start = Pose::new(DVec2::Y, qty!(90 deg));
        loc.set_pose(start).unwrap();
        assert!(loc.is_active() && loc.pose_trusted());
        assert_eq!(loc.pose().unwrap().position, start.position);
    }
}
