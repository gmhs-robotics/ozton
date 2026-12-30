use std::{io, time::Duration};

use ozton_log::{CompetitionSource, CompetitionStatus, competition::MatchStage};

use crate::TruthSnapshot;

/// Encode the pose on every sample and competition status only on changes.
#[derive(Default)]
pub struct SnapshotEncoder {
    last_status: Option<(u32, Option<MatchStage>)>,
    status_packet: Vec<u8>,
}

impl SnapshotEncoder {
    pub fn encode(&mut self, out: &mut Vec<u8>, snapshot: &TruthSnapshot) -> io::Result<()> {
        super::encode_truth_frame(out, snapshot)?;
        let state = snapshot.competition;
        let status = (state.flags, state.clock.map(|clock| clock.stage));
        if self.last_status != Some(status) {
            ozton_log::encode_in(
                &mut self.status_packet,
                super::PHYSICS_STREAM,
                CompetitionStatus::KIND,
                Some(Duration::from_micros(snapshot.time_us)),
                state.fields(CompetitionSource::Field),
            )?;
            out.extend_from_slice(&self.status_packet);
            self.last_status = Some(status);
        }
        Ok(())
    }
}
