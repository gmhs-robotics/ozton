use super::*;

/// Extract the scalar competition score from a `ScoreBreakdown` given route & field context.
pub fn extract_competition_score(
    score: Option<&ScoreBreakdown>,
    field_id: &str,
    route: &str,
) -> f64 {
    let Some(sb) = score else {
        return 0.0;
    };
    let lower_field = field_id.to_ascii_lowercase();
    let lower_route = route.to_ascii_lowercase();
    if lower_field.contains("skills")
        || matches!(sb.mode, MatchMode::CodingSkills | MatchMode::DriverSkills)
    {
        f64::from(sb.skills_score)
    } else if lower_route.contains("red") {
        f64::from(sb.red_score)
    } else if lower_route.contains("blue") {
        f64::from(sb.blue_score)
    } else {
        f64::from(sb.red_score.max(sb.blue_score).max(sb.skills_score))
    }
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
