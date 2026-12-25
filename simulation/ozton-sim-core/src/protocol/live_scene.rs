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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_round_trips_piece_and_body_poses_at_one_timestamp() -> serde_json::Result<()> {
        let truth = TruthSnapshot {
            time_us: 123_000,
            y_m: 1.5,
            ..Default::default()
        };
        let pieces = [WirePiece {
            active: true,
            kind_code: 1,
            z_m: 0.25,
            ..Default::default()
        }];
        let bodies = BTreeMap::from([(
            "chassis",
            BodyPose {
                tread_patches: Vec::new(),
                rubber_band_loops: BTreeMap::new(),
                position_m: [0.0, 1.5, 0.25],
                rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
        )]);
        let payload = LiveScene::encode(truth, &pieces, &bodies)?;
        let Some(sample) = LiveScene::decode(&payload) else {
            return Err(serde_json::Error::io(std::io::Error::other(
                "missing sample",
            )));
        };
        assert_eq!(sample.truth.time_us, truth.time_us);
        assert_eq!(sample.truth.y_m, truth.y_m);
        assert_eq!(sample.pieces.len(), pieces.len());
        assert_eq!(sample.pieces[0].z_m, pieces[0].z_m);
        assert_eq!(
            sample.bodies["chassis"].position_m,
            bodies["chassis"].position_m
        );
        assert!(LiveScene::decode(&payload[..payload.len() - 1]).is_none());
        Ok(())
    }
}
