//! A route finishing only ends a standalone autonomous run.
use ozton_sim_core::competition::RunMode;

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
