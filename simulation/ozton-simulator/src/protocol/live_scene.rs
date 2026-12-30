use std::{collections::BTreeMap, io};

use super::{BodyPose, TruthSnapshot, WirePiece};
use crate::recording::{BODY_POSES, FIELD_OBJECTS, PHYSICS_STREAM, encode_truth_frame, receive};

/// Viewport projection of one on-demand sample. It uses the same records as
/// capture, but does not advance the periodic archive's clock or status.
pub struct LiveScene {
    pub truth: TruthSnapshot,
    pub pieces: Vec<WirePiece>,
    pub bodies: BTreeMap<String, BodyPose>,
    records: Box<[u8]>,
}

impl LiveScene {
    /// Original validated sample for telemetry subscribers, independent of rendering.
    pub fn records(&self) -> &[u8] {
        &self.records
    }

    pub fn encode(
        truth: TruthSnapshot,
        pieces: &[WirePiece],
        bodies: &BTreeMap<&str, BodyPose>,
    ) -> io::Result<Vec<u8>> {
        let mut records = Vec::new();
        encode_truth_frame(&mut records, &truth)?;
        let mut chunks = Vec::new();
        for (kind, payload) in [
            (FIELD_OBJECTS, WirePiece::encode_batch(pieces)),
            (BODY_POSES, serde_json::to_vec(bodies)?),
        ] {
            ozton_log::observation::encode_in(
                PHYSICS_STREAM,
                &mut chunks,
                kind,
                truth.time_us,
                &payload,
            )?;
            records.extend_from_slice(&chunks);
        }
        Ok(records)
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        let packets = receive::packets(payload)?;
        let (first, rest) = packets.split_first()?;
        let truth = receive::truth(first)?;
        let (objects, bodies) = rest.split_at(rest.iter().position(|p| p.kind() == BODY_POSES)?);
        let pieces = receive::chunks(objects, FIELD_OBJECTS)?;
        let count = u16::from_le_bytes(pieces.get(..2)?.try_into().ok()?);
        if WirePiece::batch_len(count) != pieces.len() {
            return None;
        }
        Some(Self {
            records: payload.into(),
            truth,
            pieces: WirePiece::decode_batch(&pieces),
            bodies: serde_json::from_slice(&receive::chunks(bodies, BODY_POSES)?).ok()?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn viewport_is_a_complete_native_group() {
        let truth = TruthSnapshot {
            time_us: 42,
            competition: crate::competition::MatchTiming {
                ready_s: 1,
                autonomous_s: 1,
                intermission_s: 0,
                driver_s: 0,
            }
            .snapshot(1234),
            colliding: true,
            pitch_rad: 0.123456789,
            ..Default::default()
        };
        let mut bytes =
            LiveScene::encode(truth, &[WirePiece::default(); 200], &BTreeMap::new()).unwrap();
        let mut decoder = ozton_log::Decoder::default();
        decoder.push(&bytes);
        assert_eq!(
            decoder
                .by_ref()
                .map(|p| p.kind().to_owned())
                .collect::<Vec<_>>(),
            ["ROBOT_POSE", FIELD_OBJECTS, FIELD_OBJECTS, BODY_POSES]
        );
        assert_eq!(decoder.discarded_bytes(), 0);
        let scene = LiveScene::decode(&bytes).unwrap();
        assert_eq!(scene.records(), bytes);
        assert_eq!(scene.truth.pitch_rad, truth.pitch_rad);
        assert_eq!(scene.truth.competition, truth.competition);
        assert!(scene.truth.colliding);
        assert_eq!(scene.pieces.len(), 200);
        bytes.pop();
        assert!(LiveScene::decode(&bytes).is_none());
    }
}
