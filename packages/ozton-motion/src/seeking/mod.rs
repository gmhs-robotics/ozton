//! Shared execution for independently typed motion controllers (`Basic`, `Boomerang`,
//! `PurePursuit`, `Ramsete`, `LtvLqr`).

mod controllers;
mod seek;

use std::time::{Duration, Instant};

pub use controllers::{Basic, Boomerang, LtvLqr, PurePursuit, Ramsete};
use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking, MotionGeometry, WheelActuation};
use ozton_localization::LocalizationEstimate;
use ozton_math::{
    path::{Path, PathSample},
    uom::si::f64::Length,
};
pub use seek::SeekMotion;

use crate::{MotionConfig, MotionError, motion::MotionDrive};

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

#[cfg(target_os = "vexos")]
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
    drive
        .brake_drive(BrakeMode::Coast)
        .map_err(MotionError::StopFailed)?;
    let started = Instant::now();
    let mut warned = false;
    while started.elapsed() < duration {
        if !drive.motion_active() {
            return Err(MotionError::Cancelled);
        }
        if !warned && !drive.localization.pose_trusted() {
            warned = true;
            ozton_diagnostics::log_event!(Warn, "localization", "Initial pose confidence is low");
        }
        let deadline = Instant::now() + config.timing.period;
        #[cfg(target_os = "vexos")]
        vexide::time::sleep_until(deadline).await;
        #[cfg(not(target_os = "vexos"))]
        {
            let rem = deadline.saturating_duration_since(Instant::now());
            if !rem.is_zero() {
                std::thread::sleep(rem);
            }
        }
    }
    Ok(())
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
    drive
        .brake_drive(BrakeMode::Coast)
        .map_err(MotionError::StopFailed)?;
    drive.localization.request_distance_reset();
    let started = Instant::now();
    let result = loop {
        if !drive.motion_active() {
            break Err(MotionError::Cancelled);
        }
        if let Some(fb) = drive.localization.feedback()?
            && fb.reset_accepted
        {
            break Ok(true);
        }
        if started.elapsed() >= timeout {
            break Ok(false);
        }
        let deadline = Instant::now() + config.timing.period;
        #[cfg(target_os = "vexos")]
        vexide::time::sleep_until(deadline).await;
        #[cfg(not(target_os = "vexos"))]
        {
            let rem = deadline.saturating_duration_since(Instant::now());
            if !rem.is_zero() {
                std::thread::sleep(rem);
            }
        }
    };
    drive.localization.cancel_distance_reset();
    result
}
