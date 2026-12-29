use super::*;

/// Extract the scalar competition score from a `ScoreRecord` given route & field context.
pub fn extract_competition_score(score: Option<&ScoreRecord>, field_id: &str, route: &str) -> f64 {
    let Some(sb) = score else {
        return 0.0;
    };
    let game = ozton_simulator::games::ProjectGame::find(&sb.game_id);
    // Older callers may only supply a layout alongside the totals.
    if game.is_none()
        && FieldRegistry::builtin(field_id).is_some_and(|layout| {
            matches!(
                layout.mode,
                ozton_simulator::MatchMode::DriverSkills | ozton_simulator::MatchMode::CodingSkills
            )
        })
    {
        return f64::from(sb.skills_score);
    }
    let points = game.map_or_else(|| sb.points_for_route(route), |g| g.objective(sb, route));
    f64::from(points)
}

/// Compute composite autonomous optimization objective:
/// `score * 10.0 + completed_bonus - duration_s - collision_penalty`.
pub fn score_rollout_objective(outcome: &RolloutOutcome, field_id: &str, route: &str) -> f64 {
    let score_pts = extract_competition_score(outcome.score.as_ref(), field_id, route);
    let completed_bonus = if outcome.success.unwrap_or(outcome.completed) {
        100.0
    } else {
        0.0
    };
    let collision_penalty = outcome.collision_time_s * 20.0;
    score_pts * 10.0 + completed_bonus - outcome.duration_s - collision_penalty
}
