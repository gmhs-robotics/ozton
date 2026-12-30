//! Scheduled truth frames append a clock after the optional screen plane.
//! Legacy and manual frames have neither an inferred stage nor a countdown.
use super::TruthSnapshot;
use crate::competition::{MatchClock, MatchStage};

const LEN: usize = 1 + 8 + 8;
const PLANE: usize = 36;
const STAGES: [MatchStage; 5] = [
    MatchStage::Ready,
    MatchStage::Autonomous,
    MatchStage::Intermission,
    MatchStage::Driver,
    MatchStage::Complete,
];

pub(super) fn encode(bytes: &mut Vec<u8>, clock: MatchClock) {
    bytes.push(
        STAGES
            .iter()
            .position(|stage| *stage == clock.stage)
            .unwrap() as u8,
    );
    bytes.extend(clock.elapsed_ms.to_le_bytes());
    bytes.extend(clock.remaining_ms.unwrap_or(u64::MAX).to_le_bytes());
}

pub(super) fn split(bytes: &[u8]) -> Option<(&[u8], Option<MatchClock>)> {
    let extra = bytes.len().checked_sub(TruthSnapshot::WIRE_LEN)?;
    if matches!(extra, 0 | PLANE) {
        return Some((bytes, None));
    }
    if extra != LEN && extra != PLANE + LEN {
        return None;
    }
    let (body, clock) = bytes.split_at(bytes.len() - LEN);
    let remaining = u64::from_le_bytes(clock[9..].try_into().ok()?);
    Some((
        body,
        Some(MatchClock {
            stage: *STAGES.get(usize::from(clock[0]))?,
            elapsed_ms: u64::from_le_bytes(clock[1..9].try_into().ok()?),
            remaining_ms: (remaining != u64::MAX).then_some(remaining),
        }),
    ))
}

#[cfg(test)]
#[test]
fn scheduled_and_legacy_truth_round_trip() {
    use crate::competition::{MatchTiming, Snapshot};
    let timing = MatchTiming {
        ready_s: 1,
        autonomous_s: 1,
        intermission_s: 1,
        driver_s: 1,
    };
    for competition in (0..16)
        .map(Snapshot::from_flags)
        .chain((0..=4).map(|i| timing.snapshot(i * 1000)))
    {
        let bytes = TruthSnapshot {
            competition,
            ..Default::default()
        }
        .encode();
        assert_eq!(
            TruthSnapshot::decode(&bytes).unwrap().competition,
            competition
        );
    }
}
