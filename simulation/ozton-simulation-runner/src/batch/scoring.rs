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
