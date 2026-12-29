use std::collections::BTreeMap;

use super::{BodyPose, TruthSnapshot, WirePiece};

/// A coherent viewport sample taken after a simulator step.
pub struct LiveScene {
    pub truth: TruthSnapshot,
    pub pieces: Vec<WirePiece>,
    pub bodies: BTreeMap<String, BodyPose>,
}

impl LiveScene {
    pub fn encode(
        truth: TruthSnapshot,
        pieces: &[WirePiece],
        bodies: &BTreeMap<&str, BodyPose>,
    ) -> serde_json::Result<Vec<u8>> {
        let truth = truth.encode();
        let pieces = WirePiece::encode_batch(pieces);
        let mut payload = Vec::with_capacity(1 + truth.len() + pieces.len());
        payload.push(truth.len() as u8);
        payload.extend(truth);
        payload.extend(pieces);
        serde_json::to_writer(&mut payload, bodies)?;
        Ok(payload)
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        let (&truth_len, payload) = payload.split_first()?;
        let (truth, payload) = payload.split_at_checked(usize::from(truth_len))?;
        let count = u16::from_le_bytes(payload.get(..2)?.try_into().ok()?);
        let (pieces, bodies) = payload.split_at_checked(WirePiece::batch_len(count))?;
        Some(Self {
            truth: TruthSnapshot::decode(truth)?,
            pieces: WirePiece::decode_batch(pieces),
            bodies: serde_json::from_slice(bodies).ok()?,
        })
    }
}
