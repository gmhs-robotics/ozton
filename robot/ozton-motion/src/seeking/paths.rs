//! Binding generated trajectories and borrowed paths to a controller.
use std::time::Duration;

use ozton_math::{
    geometry::DVec2,
    path::{Limits, Path, PathError, PathSample},
    uom::si::f64::Length,
};

use super::{DifferentialModel, Engine, TravelDirection};
use crate::{
    MotionConfig, MotionError, PathConfig,
    pursuit::{Guidance, profiled::ProfiledFollower},
};

/// One host-profiled path. The sample table stays in static storage.
///
/// Supply the output of `path.samples()` and `path.limits().as_array()`
/// together. The first limit is the track width in metres.
#[derive(Clone, Copy, Debug)]
pub struct StaticPath {
    samples: &'static [PathSample],
    limits: [f64; 7],
    travel: TravelDirection,
}

impl StaticPath {
    /// A path surveyed for forward travel.
    pub const fn new(samples: &'static [PathSample], limits: [f64; 7]) -> Self {
        Self {
            samples,
            limits,
            travel: TravelDirection::Forward,
        }
    }

    fn validate(self) -> Result<Path, PathError> {
        Path::from_precomputed(self.samples, Limits::from_array(self.limits))
    }

    /// Require this direction on the controller, e.g. for reverse clearance.
    #[must_use]
    pub const fn with_travel(mut self, travel: TravelDirection) -> Self {
        self.travel = travel;
        self
    }
}

enum Source<'a> {
    Generated(Result<Path, PathError>, TravelDirection),
    Prepared(&'a Path),
}

/// Input to a path follower. Pass a [`StaticPath`] or a borrowed [`Path`] directly.
pub struct FollowPath<'a> {
    source: Source<'a>,
    guidance: Option<(Duration, Guidance)>,
}

impl From<StaticPath> for FollowPath<'_> {
    fn from(path: StaticPath) -> Self {
        // Validate once at binding, retaining any error for the guarded run.
        Self {
            source: Source::Generated(path.validate(), path.travel),
            guidance: None,
        }
    }
}

impl<'a> From<&'a Path> for FollowPath<'a> {
    fn from(path: &'a Path) -> Self {
        Self {
            source: Source::Prepared(path),
            guidance: None,
        }
    }
}

impl FollowPath<'_> {
    pub(super) fn prepare<E>(
        &mut self,
        engine: Engine,
        width: Length,
        period: Duration,
    ) -> Result<(), MotionError<E>> {
        let travel = engine.travel.unwrap_or(TravelDirection::Forward);
        let path = match &self.source {
            Source::Generated(Ok(path), required)
                if travel == *required && compatible(path, engine.config, width) =>
            {
                path
            }
            // Existing prepared profiles can deliberately use lower speed limits.
            Source::Prepared(path) if path.limits().matches_width(width) => path,
            _ => return Err(MotionError::Configuration),
        };
        if self.guidance.as_ref().is_none_or(|(dt, _)| *dt != period) {
            let guidance = Guidance::prepare(
                path,
                engine.config.path,
                period,
                travel == TravelDirection::Backward,
            )
            .ok_or(MotionError::Configuration)?;
            self.guidance = Some((period, guidance));
        }
        Ok(())
    }

    pub(super) fn follower(
        &mut self,
        mut config: PathConfig,
        offset: DVec2,
    ) -> Option<ProfiledFollower<'_>> {
        if config.arrival_reference == DVec2::ZERO {
            config.arrival_reference = offset;
        }
        let path = match &self.source {
            Source::Generated(path, _) => path.as_ref().ok()?,
            Source::Prepared(path) => path,
        };
        Some(ProfiledFollower::new(path, config, self.guidance.take()?.1))
    }
}

fn compatible(path: &Path, config: MotionConfig, width: Length) -> bool {
    config.path_limits(width).matches(path.limits().as_array())
}

/// Validate and borrow a host-generated table for callers that need a [`Path`].
pub fn prepare_path<M: DifferentialModel, T, L>(
    drive: &ozton_drivetrain::Drivetrain<M, T, L>,
    config: MotionConfig,
    samples: &'static [PathSample],
    generated_limits: [f64; 7],
) -> Result<Path, MotionError<M::Error>> {
    let width = drive
        .model
        .track_width()
        .ok_or(MotionError::Configuration)?;
    let path = StaticPath::new(samples, generated_limits)
        .validate()
        .map_err(|_| MotionError::Configuration)?;
    if !compatible(&path, config, width) {
        return Err(MotionError::Configuration);
    }
    Ok(path)
}

#[cfg(all(test, not(target_os = "vexos")))]
#[test]
fn host_profile_round_trips_without_copying_the_table() {
    use ozton_math::{geometry::DVec2, qty};
    let config = MotionConfig::DEFAULT;
    let limits = config.path_limits(qty!(0.3 m));
    let curve = ozton_math::path::PathBuilder::new(DVec2::ZERO, qty!(0.01 m))
        .cubic_to(DVec2::Y, DVec2::X, DVec2::ONE)
        .build(limits)
        .unwrap();
    let samples = Box::leak(Box::new(curve)).samples();
    let descriptor = StaticPath::new(samples, limits.as_array());
    for config in [
        config,
        super::Ramsete::new().config(),
        super::LtvLqr::new().config(),
    ] {
        let mut bound = FollowPath::from(descriptor);
        let engine = Engine {
            config,
            travel: None,
        };
        let dt = config.timing.period;
        bound.prepare::<()>(engine, limits.track_width, dt).unwrap();
        let offset = DVec2::new(-0.02, 0.18);
        let mut follower = bound.follower(config.path, offset).unwrap();
        assert_eq!(follower.arrival_reference(), offset);
        assert!(std::ptr::eq(follower.path().samples(), samples));
        let pose = samples[0].pose;
        follower.command(pose, false, dt, 1.);
        let wheels = follower.command(pose, false, dt, 1.);
        assert!(
            wheels
                .into_iter()
                .all(|speed| speed.is_finite() && speed > 0.)
        );
    }
}
