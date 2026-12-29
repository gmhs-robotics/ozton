//! A route finishing only ends a standalone autonomous run.
use std::time::Duration;

use ozton_simulator::{competition::RunMode, physics::PHYSICS_TICK};

use crate::RunError;

/// End at the first complete physics tick at or after the requested time.
/// The simulated V5 SDK reports elapsed milliseconds as a u32.
pub fn rollout_duration(seconds: f64) -> Result<Duration, RunError> {
    let requested = Duration::try_from_secs_f64(seconds)
        .ok()
        .filter(|d| !d.is_zero() && *d <= Duration::from_millis(u64::from(u32::MAX)))
        .ok_or_else(|| {
            RunError::Sim("Duration must be positive and fit the V5 millisecond clock".into())
        })?;
    let ticks = requested.as_nanos().div_ceil(PHYSICS_TICK.as_nanos());
    Ok(PHYSICS_TICK * ticks as u32)
}

pub(super) fn incomplete_reason(
    mode: RunMode,
    expects_route: bool,
    route_finished: bool,
    final_us: Option<u64>,
    duration_s: f64,
) -> Option<String> {
    if matches!(mode, RunMode::Autonomous) && (expects_route || route_finished) {
        return (!route_finished).then(|| "Timed out before route completion".into());
    }
    let target_us = (duration_s * 1e6).round() as u64;
    if final_us.is_none_or(|us| us < target_us) {
        return Some("Simulation ended before the requested duration".into());
    }
    if let RunMode::Match(timing) = mode
        && timing.phase(target_us / 1000).1.is_some()
    {
        return Some("Requested duration ended before the match finished".into());
    }
    None
}
