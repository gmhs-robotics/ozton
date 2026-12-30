use std::collections::BTreeMap;

use ozton_log::Source;

use crate::{
    log::{Row, Session},
    AnalysisError,
};

/// Reject contradictory declarations even if the truth and hardware use
/// different stream IDs or arrive after the input was attached.
#[derive(Default)]
pub(crate) struct Associations {
    simulated: BTreeMap<String, bool>,
}

impl Associations {
    pub(crate) fn observe(&mut self, entity: &str, row: &Row) -> Result<(), AnalysisError> {
        let simulated = match row.kind.as_str() {
            Source::KIND => Source::from_fields(row.fields()) == Some(Source::Simulation),
            "ROBOT_POSE" if row.pose_role() == Some("truth") => true,
            _ => return Ok(()),
        };
        self.check(entity, simulated)
    }

    pub(crate) fn session(&mut self, entity: &str, session: &Session) -> Result<(), AnalysisError> {
        for source in session.stream_sources.values().flatten() {
            self.check(entity, *source == Source::Simulation)?;
        }
        if session.pose_tracks.contains_key(super::TRUTH_POSE_STREAM) {
            self.check(entity, true)?;
        }
        Ok(())
    }

    fn check(&mut self, entity: &str, simulated: bool) -> Result<(), AnalysisError> {
        match self.simulated.get(entity) {
            Some(&previous) if previous != simulated => {
                return Err(format!(
                    "Simulation and physical observations cannot share entity {entity}"
                )
                .into())
            }
            Some(_) => {}
            None => {
                self.simulated.insert(entity.to_owned(), simulated);
            }
        }
        Ok(())
    }
}
