pub use ozton_scene::simulation::*;
use ozton_simulator::MatchMode;

use crate::{log::Session, scene::FieldLayout};

pub fn field_layout(id: &str) -> Option<FieldLayout> {
    Some(mode_layout(
        ozton_simulator::FieldRegistry::builtin(id)?.mode,
    ))
}
fn mode_layout(mode: MatchMode) -> FieldLayout {
    match mode {
        MatchMode::Practice => FieldLayout::Empty,
        MatchMode::DriverSkills | MatchMode::CodingSkills => FieldLayout::Skills,
        MatchMode::HeadToHead => FieldLayout::Match,
    }
}

fn context(session: &Session) -> Option<&crate::log::Row> {
    session
        .rows
        .iter()
        .take_while(|row| row.time.is_none())
        .find(|row| {
            row.kind == "STREAM_CONTEXT"
                && (!row.text("field").is_empty() || !row.text("game").is_empty())
        })
}
pub fn recorded_game_id(session: &Session) -> Option<String> {
    if let Some(id) = context(session)
        .map(|row| row.text("game"))
        .filter(|id| !id.is_empty())
    {
        return Some(id.to_owned());
    }
    Some(sim_score_at(session, session.duration)?.game_id).filter(|id| !id.is_empty())
}

/// Older recordings identify their layout only in score frames.
pub fn recorded_layout(session: &Session) -> Option<FieldLayout> {
    context(session)
        .and_then(|row| field_layout(row.text("field")))
        .or_else(|| {
            let score = sim_score_at(session, session.duration)?;
            Some(field_layout(&score.field_id).unwrap_or_else(|| mode_layout(score.mode)))
        })
}

/// Returns a score breakdown only when the active layout matches a scored recording.
pub fn competition_score_at(
    session: &Session,
    t: f64,
    layout: Option<crate::scene::FieldLayout>,
) -> Option<ozton_simulator::ScoreRecord> {
    let score = sim_score_at(session, t)?;
    score_matches(&score, layout).then_some(score)
}

pub(crate) fn score_matches(
    score: &ozton_simulator::ScoreRecord,
    layout: Option<FieldLayout>,
) -> bool {
    let recorded = field_layout(&score.field_id).unwrap_or_else(|| mode_layout(score.mode));
    recorded != FieldLayout::Empty && layout.is_none_or(|l| l == recorded)
}
