use std::{io, time::Duration};

use ozton_log::{competition::MatchStage, CompetitionSource, CompetitionStatus};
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

#[test]
fn field_log_keeps_disabled_selection_and_only_observed_times() {
    use ozton_simulator::competition::{MatchTiming, Snapshot, AUTONOMOUS, DISABLED};
    let mut encoder = SnapshotEncoder::default();
    let mut bytes = Vec::new();
    let mut decoder = ozton_log::Decoder::default();
    let timing = MatchTiming {
        ready_s: 1,
        autonomous_s: 1,
        intermission_s: 0,
        driver_s: 0,
    };
    for (time_us, competition) in [
        (0, Snapshot::from_flags(DISABLED)),
        (1000, Snapshot::from_flags(DISABLED | AUTONOMOUS)),
        (2000, timing.snapshot(0)),
        (3000, timing.snapshot(1)),
        (1_002_000, timing.snapshot(1000)),
        (2_002_000, timing.snapshot(2000)),
    ] {
        encoder
            .encode(
                &mut bytes,
                &TruthSnapshot {
                    time_us,
                    competition,
                    ..Default::default()
                },
            )
            .unwrap();
        decoder.push(&bytes);
    }
    let rows: Vec<_> = decoder
        .filter(|p| p.kind() == CompetitionStatus::KIND)
        .map(|p| crate::log::Row::from_packet(&p, 0))
        .collect();
    assert_eq!(rows.len(), 5);
    assert_eq!(rows[1].text("mode"), "disabled");
    assert_eq!(rows[1].text("selected_mode"), "autonomous");
    assert_eq!(rows[1].num("remaining_ms"), None);
    assert_eq!(rows[2].num("remaining_ms"), Some(1000.));
    assert_eq!(rows[3].text("mode"), "autonomous");
    assert_eq!(rows[4].text("stage"), "complete");
    assert_eq!(rows[4].num("remaining_ms"), None);
}
