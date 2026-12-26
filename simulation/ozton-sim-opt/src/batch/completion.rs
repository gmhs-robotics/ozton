//! A route finishing only ends a standalone autonomous run.
use std::time::Duration;

use ozton_sim_core::{competition::RunMode, physics::PHYSICS_TICK};

use crate::OptError;

/// End at the first complete physics tick at or after the requested time.
/// The simulated V5 SDK reports elapsed milliseconds as a u32.
pub fn rollout_duration(seconds: f64) -> Result<Duration, OptError> {
    let requested = Duration::try_from_secs_f64(seconds)
        .ok()
        .filter(|d| !d.is_zero() && *d <= Duration::from_millis(u64::from(u32::MAX)))
        .ok_or_else(|| {
            OptError::Sim("Duration must be positive and fit the V5 millisecond clock".into())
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn duration_respects_requested_ticks_and_the_sdk_clock() {
        for (seconds, ms) in [(0.0004, 1), (0.125, 125), (0.1251, 126), (361.025, 361025)] {
            assert_eq!(
                rollout_duration(seconds).unwrap(),
                Duration::from_millis(ms)
            );
        }
        for seconds in [0., -1., f64::NAN, f64::INFINITY, f64::MAX, 4294967.296] {
            assert!(rollout_duration(seconds).is_err());
        }
    }

    #[test]
    fn practice_and_match_have_their_own_completion_conditions() {
        for mode in [RunMode::Disabled, RunMode::Driver] {
            assert_eq!(
                incomplete_reason(mode, false, false, Some(2_000_000), 2.),
                None
            );
            assert!(incomplete_reason(mode, false, false, None, 2.).is_some());
        }
        let mode = RunMode::Match(Default::default());
        assert!(incomplete_reason(mode, true, true, Some(20_000_000), 20.).is_some());
        assert_eq!(
            incomplete_reason(mode, false, false, Some(126_000_000), 126.),
            None
        );
        assert_eq!(
            incomplete_reason(RunMode::Autonomous, false, false, Some(10_000_000), 10.),
            None
        );
        assert!(
            incomplete_reason(RunMode::Autonomous, true, false, Some(10_000_000), 10.).is_some()
        );
    }
}
