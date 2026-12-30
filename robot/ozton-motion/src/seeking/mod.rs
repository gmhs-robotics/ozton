//! Shared execution for independently typed motion controllers (`Basic`, `Boomerang`,
//! `PurePursuit`, `Ramsete`, `LtvLqr`).

mod controllers;
mod seek;

use std::time::Duration;

pub use controllers::{Basic, Boomerang, LtvLqr, PurePursuit, Ramsete};
use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking, MotionGeometry, WheelActuation};
use ozton_localization::LocalizationEstimate;
use ozton_math::{
    path::{Path, PathSample},
    uom::si::f64::Length,
};
pub use seek::SeekMotion;

use crate::{Motion, MotionConfig, MotionContext, MotionError, MotionOps, Wait};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TravelDirection {
    Forward,
    Backward,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Engine {
    pub(crate) config: MotionConfig,
    pub(crate) travel: Option<TravelDirection>,
}

/// Model capabilities needed by differential closed-loop motion controllers.
pub trait DifferentialModel:
    Drive + WheelActuation + HasBraking<BrakeError = Self::Error> + MotionGeometry
{
    fn track_width(&self) -> Option<Length>;
}

impl<G: MotionGeometry> DifferentialModel for ozton_drivetrain::Differential<G> {
    fn track_width(&self) -> Option<Length> {
        ozton_drivetrain::Differential::track_width(self)
    }
}

/// Hold the drivetrain still while localization settles.
pub async fn settle<M: DifferentialModel, T, L: LocalizationEstimate>(
    drive: &mut Drivetrain<M, T, L>,
    config: MotionConfig,
    duration: Duration,
) -> Result<(), MotionError<M::Error>> {
    let Some(width) = drive.model.track_width() else {
        return Err(MotionError::Configuration);
    };
    if !config.valid() || !config.options(width).valid() {
        return Err(MotionError::Configuration);
    }
    let wait = Wait::new(duration);
    #[cfg(feature = "logging")]
    let wait = wait.when(
        |d: &Drivetrain<M, T, L>| !d.localization.pose_trusted(),
        || ozton_diagnostics::log_event!(Warn, "localization", "Initial pose confidence is low"),
    );
    wait.run_with(drive, config.timing.period).await
}

/// Validate host-generated path samples against the configured physical limits.
pub fn prepare_path<M: DifferentialModel, T, L>(
    drive: &Drivetrain<M, T, L>,
    config: MotionConfig,
    samples: &'static [PathSample],
    generated_limits: [f64; 7],
) -> Result<Path, MotionError<M::Error>> {
    let width = drive
        .model
        .track_width()
        .ok_or(MotionError::Configuration)?;
    let limits = config.path_limits(width);
    if !limits.matches(generated_limits) {
        return Err(MotionError::Configuration);
    }
    Path::from_precomputed(samples, limits).map_err(|_| MotionError::Configuration)
}

/// Request a stationary distance-sensor localization correction.
pub async fn try_distance_reset<M: DifferentialModel, T, L: LocalizationEstimate>(
    drive: &mut Drivetrain<M, T, L>,
    config: MotionConfig,
    timeout: Duration,
) -> Result<bool, MotionError<M::Error>> {
    if !config.valid() || timeout.is_zero() {
        return Err(MotionError::Configuration);
    }
    let mut accepted = false;
    DistanceReset {
        timeout,
        accepted: &mut accepted,
    }
    .run_with(drive, config.timing.period)
    .await?;
    Ok(accepted)
}

struct DistanceReset<'a> {
    timeout: Duration,
    accepted: &'a mut bool,
}
impl MotionOps for DistanceReset<'_> {}
impl<M: DifferentialModel, T, L: LocalizationEstimate> Motion<Drivetrain<M, T, L>>
    for DistanceReset<'_>
{
    type Error = MotionError<M::Error>;
    async fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.reset_stage();
        ctx.check_hooks()?;
        ctx.brake(BrakeMode::Coast)?;
        // Dropping the future must also withdraw the outstanding sensor request.
        struct Request<'a, 'c, M: DifferentialModel, T, L: LocalizationEstimate>(
            &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
        );
        impl<M: DifferentialModel, T, L: LocalizationEstimate> Drop for Request<'_, '_, M, T, L> {
            fn drop(&mut self) {
                self.0.observations().localization.cancel_distance_reset();
            }
        }
        ctx.observations().localization.request_distance_reset();
        let request = Request(ctx);
        request
            .0
            .ticks(false, |ctx, tick| {
                *self.accepted = ctx
                    .observations()
                    .localization
                    .feedback()?
                    .is_some_and(|fb| fb.reset_accepted);
                Ok(*self.accepted || tick.elapsed >= self.timeout)
            })
            .await
    }
}
