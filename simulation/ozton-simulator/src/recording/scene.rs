use std::io;

use super::{power, snapshot::SnapshotEncoder};
use crate::{ScoreRecord, protocol::*};

/// Decode once so capture and live consumers see the same sample.
pub enum SceneFrame<'a> {
    Truth(TruthSnapshot),
    Hardware(SimHardwareStats),
    Score(ScoreRecord),
    Pieces(&'a [u8]),
    Bodies(&'a [u8]),
    Joints(&'a [u8]),
    JointPositions(&'a [WireJoint]),
    Display(&'a [u8]),
}

impl<'a> SceneFrame<'a> {
    pub fn decode(kind: u8, body: &'a [u8]) -> Option<Self> {
        Some(match kind {
            MSG_TRUTH => Self::Truth(TruthSnapshot::decode(body)?),
            MSG_STATS => Self::Hardware(decode_stats(body)?),
            MSG_SCORE => Self::Score(decode_score(body)?),
            MSG_PIECES => Self::Pieces(body),
            MSG_BODIES => Self::Bodies(body),
            MSG_JOINTS => Self::Joints(body),
            MSG_DISPLAY => Self::Display(body),
            _ => return None,
        })
    }
}

/// Untimed scene frames belong to the most recent truth sample in this run.
#[derive(Default)]
pub struct SceneEncoder {
    time_us: u64,
    snapshots: SnapshotEncoder,
    fidelity: Option<crate::SimFidelity>,
    bytes: Vec<u8>,
}

impl SceneEncoder {
    pub fn encode(&mut self, frame: &SceneFrame<'_>) -> io::Result<&[u8]> {
        let out = &mut self.bytes;
        match frame {
            SceneFrame::Truth(snap) => {
                self.time_us = snap.time_us;
                self.snapshots.encode(out, snap)?;
            }
            SceneFrame::Hardware(stats) => {
                power::encode_hardware(out, stats)?;
                let mut packet = Vec::new();
                ozton_log::encode_in(
                    &mut packet,
                    super::PHYSICS_STREAM,
                    "SIM_PERFORMANCE",
                    Some(std::time::Duration::from_micros(stats.time_us)),
                    [
                        (
                            "memory_rss_kib",
                            ozton_log::Value::Unsigned(stats.memory_rss_kib),
                        ),
                        (
                            "realtime_ratio",
                            ozton_log::Value::Number(f64::from(stats.realtime_ratio)),
                        ),
                        (
                            "sim_step_us",
                            ozton_log::Value::Number(f64::from(stats.sim_step_us)),
                        ),
                        (
                            "cpu_usage_pct",
                            ozton_log::Value::Number(f64::from(stats.cpu_usage_pct)),
                        ),
                    ],
                )?;
                out.extend_from_slice(&packet);
                if self.fidelity != Some(stats.fidelity) {
                    let json = serde_json::to_string(&stats.fidelity)?;
                    ozton_log::encode_in(
                        &mut packet,
                        super::PHYSICS_STREAM,
                        "SIM_SETTINGS",
                        Some(std::time::Duration::from_micros(stats.time_us)),
                        [
                            ("quality", ozton_log::Value::Text(stats.fidelity.name())),
                            ("fidelity", ozton_log::Value::Text(&json)),
                        ],
                    )?;
                    out.extend_from_slice(&packet);
                    self.fidelity = Some(stats.fidelity);
                }
            }
            SceneFrame::Score(score) => super::encode_score_frame(out, self.time_us, score)?,
            SceneFrame::Pieces(body) => {
                super::encode_chunked_frame(out, super::FIELD_OBJECTS, self.time_us, body)?
            }
            SceneFrame::Bodies(body) => {
                super::encode_chunked_frame(out, super::BODY_POSES, self.time_us, body)?
            }
            SceneFrame::JointPositions(joints) => {
                super::encode_joints_frame(out, self.time_us, joints)?
            }
            SceneFrame::Joints(body) => {
                super::encode_joints_frame(out, self.time_us, &decode_joints(body))?
            }
            SceneFrame::Display(body) => super::encode_display_frames(out, self.time_us, body)?,
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recording_tracks_quality_changes_without_repeating_settings() {
        let mut encoder = SceneEncoder::default();
        for (fidelity, count) in [
            (crate::SimFidelity::performance(), 1),
            (crate::SimFidelity::performance(), 0),
            (crate::SimFidelity::ultra(), 1),
        ] {
            let mut decoder = ozton_log::Decoder::default();
            let frame = SceneFrame::Hardware(SimHardwareStats {
                fidelity,
                ..Default::default()
            });
            decoder.push(encoder.encode(&frame).unwrap());
            assert_eq!(
                decoder
                    .filter(|packet| packet.kind() == "SIM_SETTINGS")
                    .count(),
                count
            );
        }
    }

    #[test]
    fn recording_keeps_live_performance_samples() {
        let mut encoder = SceneEncoder::default();
        let mut decoder = ozton_log::Decoder::default();
        let frame = SceneFrame::Hardware(SimHardwareStats {
            time_us: 1234,
            realtime_ratio: 0.5,
            sim_step_us: 1600.0,
            cpu_usage_pct: 95.0,
            ..Default::default()
        });
        decoder.push(encoder.encode(&frame).unwrap());
        assert_eq!(decoder.next().unwrap().kind(), "POWER_STATE");
        let sample = decoder
            .find(|packet| packet.kind() == "SIM_PERFORMANCE")
            .unwrap();
        assert_eq!(sample.micros(), Some(1234));
        assert!(sample.fields().any(|(name, value)| name == "realtime_ratio"
            && matches!(value, ozton_log::Value::Number(0.5))));
    }

    #[test]
    fn scene_uses_latest_truth_and_ignores_invalid_snapshots() {
        let mut encoder = SceneEncoder::default();
        let mut decoder = ozton_log::Decoder::default();
        for time_us in [0, 250, 501] {
            if time_us != 0 {
                let body = TruthSnapshot {
                    time_us,
                    ..Default::default()
                }
                .encode();
                let truth = SceneFrame::decode(MSG_TRUTH, &body).unwrap();
                encoder.encode(&truth).unwrap();
            }
            assert!(SceneFrame::decode(MSG_TRUTH, &[]).is_none());
            for (kind, expected) in [
                (MSG_BODIES, super::super::BODY_POSES),
                (MSG_PIECES, super::super::FIELD_OBJECTS),
            ] {
                let frame = SceneFrame::decode(kind, &[1, 2]).unwrap();
                decoder.push(encoder.encode(&frame).unwrap());
                let packet = decoder.next().unwrap();
                assert_eq!(packet.kind(), expected);
                assert_eq!(packet.micros(), Some(time_us));
                assert!(decoder.next().is_none());
            }
        }
    }
}
