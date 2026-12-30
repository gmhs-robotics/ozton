//! Project only the live state needed by IPC consumers. Forward the original
//! records to capture, including unrecognized kinds and diagnostic fields.
use std::io;

use ozton_log::{Decoder, Packet, PoseMethod, Value};

use super::{FIELD_SCORE, PHYSICS_STREAM, SceneEncoder, SceneFrame};
use crate::{
    SimFidelity, TruthSnapshot,
    protocol::{MSG_OBSERVATIONS, decode_score},
};

#[derive(Default)]
pub struct SceneDecoder {
    legacy: SceneEncoder,
    fidelity: Option<SimFidelity>,
}

pub struct Group<'a> {
    pub records: &'a [u8],
    pub frame: Option<SceneFrame<'a>>,
}

impl SceneDecoder {
    pub fn receive<'a>(&'a mut self, kind: u8, body: &'a [u8]) -> io::Result<Option<Group<'a>>> {
        if kind != MSG_OBSERVATIONS {
            // Already-built simulator binaries may still use the original IPC.
            let Some(frame) = SceneFrame::decode(kind, body) else {
                return Ok(None);
            };
            return Ok(Some(Group {
                records: self.legacy.encode(&frame)?,
                frame: Some(frame),
            }));
        }
        let invalid =
            || io::Error::new(io::ErrorKind::InvalidData, "invalid simulator OZLOG group");
        let packets = packets(body).ok_or_else(invalid)?;
        let first = packets.first().ok_or_else(invalid)?;
        let frame = match first.kind() {
            "ROBOT_POSE" => Some(SceneFrame::Truth(truth(first).ok_or_else(invalid)?)),
            FIELD_SCORE => {
                let bytes = chunks(&packets, FIELD_SCORE).ok_or_else(invalid)?;
                Some(SceneFrame::Score(decode_score(&bytes).ok_or_else(invalid)?))
            }
            "POWER_STATE" => {
                let stats = super::power::decode(&packets, self.fidelity).ok_or_else(invalid)?;
                self.fidelity = Some(stats.fidelity);
                Some(SceneFrame::Hardware(stats))
            }
            _ => None,
        };
        Ok(Some(Group {
            records: body,
            frame,
        }))
    }
}

pub(crate) fn packets(bytes: &[u8]) -> Option<Vec<Packet>> {
    let mut decoder = Decoder::default();
    decoder.push(bytes);
    let packets = decoder.by_ref().collect::<Vec<_>>();
    let time = packets.first()?.micros()?;
    (decoder.discarded_bytes() == 0
        && !decoder.trailing()
        && packets
            .iter()
            .all(|p| p.stream_id() == PHYSICS_STREAM && p.micros() == Some(time)))
    .then_some(packets)
}

pub(super) fn field<'a>(packet: &'a Packet, name: &str) -> Option<Value<'a>> {
    packet.fields().find_map(|(k, v)| (k == name).then_some(v))
}

pub(crate) fn chunks(packets: &[Packet], kind: &str) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    for (index, packet) in packets.iter().enumerate() {
        if packet.kind() != kind
            || field(packet, "chunk")? != Value::Unsigned(index as u64)
            || field(packet, "chunks")? != Value::Unsigned(packets.len() as u64)
        {
            return None;
        }
        let Value::Bytes(payload) = field(packet, "payload")? else {
            return None;
        };
        if payload.is_empty() || payload.len() > super::RECORDING_CHUNK_BYTES {
            return None;
        }
        bytes.extend_from_slice(payload);
    }
    (!bytes.is_empty()).then_some(bytes)
}

pub(crate) fn truth(packet: &Packet) -> Option<TruthSnapshot> {
    let pose = packet.robot_pose()?;
    if pose.method != PoseMethod::Truth {
        return None;
    }
    use ozton_log::competition::{MatchClock, MatchStage, Snapshot};
    let mut comp_status = None;
    let (mut stage, mut elapsed_ms, mut remaining_ms) = (None, None, None);
    let mut colliding = None;
    let mut snap = TruthSnapshot {
        time_us: packet.micros()?,
        x_m: pose.x_m,
        y_m: pose.y_m,
        heading_rad: pose.heading_rad,
        ..Default::default()
    };
    for (name, value) in packet.fields() {
        match (name, value) {
            ("z_m", Value::Number(v)) => snap.z_m = v,
            ("pitch_rad", Value::Number(v)) => snap.pitch_rad = v,
            ("roll_rad", Value::Number(v)) => snap.roll_rad = v,
            ("vx_mps", Value::Number(v)) => snap.vx_mps = v,
            ("vy_mps", Value::Number(v)) => snap.vy_mps = v,
            ("omega_radps", Value::Number(v)) => snap.omega_radps = v,
            ("slip_left_mps", Value::Number(v)) => snap.slip_left_mps = v,
            ("slip_right_mps", Value::Number(v)) => snap.slip_right_mps = v,
            ("comp_status", Value::Unsigned(v)) => comp_status = Some(v.try_into().ok()?),
            ("stage", Value::Text(s)) => stage = Some(MatchStage::named(s)?),
            ("elapsed_ms", Value::Unsigned(v)) => elapsed_ms = Some(v),
            ("remaining_ms", Value::Unsigned(v)) => remaining_ms = Some(v),
            ("colliding", Value::Bool(v)) => colliding = Some(v),
            ("screen_plane", Value::Text(v)) => {
                snap.screen_plane = Some(serde_json::from_str(v).ok()?)
            }
            _ => {}
        }
    }
    snap.competition = Snapshot::from_flags(comp_status?);
    if stage.is_some() || elapsed_ms.is_some() || remaining_ms.is_some() {
        snap.competition.clock = Some(MatchClock {
            stage: stage?,
            elapsed_ms: elapsed_ms?,
            remaining_ms,
        });
    }
    snap.colliding = colliding?;
    Some(snap)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{SimHardwareStats, protocol::MSG_OBSERVATIONS};

    #[test]
    fn score_groups_preserve_all_chunks_and_the_original_archive_bytes() {
        let mut send = SceneEncoder::default();
        let mut receive = SceneDecoder::default();
        let score = crate::ScoreRecord {
            red_score: 7,
            state: serde_json::Value::String("x".repeat(9000)),
            ..Default::default()
        };
        let bytes = send.encode(&SceneFrame::Score(score.clone())).unwrap();
        let group = receive.receive(MSG_OBSERVATIONS, bytes).unwrap().unwrap();
        assert!(std::ptr::eq(bytes, group.records));
        let Some(SceneFrame::Score(actual)) = group.frame else {
            panic!()
        };
        assert_eq!(actual, score);
        let first = packets(bytes).unwrap().remove(0);
        assert!(receive.receive(MSG_OBSERVATIONS, first.bytes()).is_err());
    }

    #[test]
    fn hardware_retains_power_cables_and_settings_across_groups() {
        let mut send = SceneEncoder::default();
        let mut receive = SceneDecoder::default();
        for time_us in [1, 2] {
            let mut stats = SimHardwareStats {
                time_us,
                memory_rss_kib: 40000,
                battery_energy_wh: 8.5,
                brain_powered: true,
                fidelity: SimFidelity::ultra(),
                ..Default::default()
            };
            stats.cables.entry("lift".into()).or_default().path_m = 0.67;
            let bytes = send.encode(&SceneFrame::Hardware(stats)).unwrap();
            let group = receive.receive(MSG_OBSERVATIONS, bytes).unwrap().unwrap();
            assert!(std::ptr::eq(bytes, group.records));
            let Some(SceneFrame::Hardware(stats)) = group.frame else {
                panic!()
            };
            assert_eq!(stats.time_us, time_us);
            assert_eq!(stats.fidelity, SimFidelity::ultra());
            assert_eq!(stats.memory_rss_kib, 40000);
            assert_eq!(stats.battery_energy_wh, 8.5);
            assert_eq!(stats.cables["lift"].path_m, 0.67);
            assert!(
                receive
                    .receive(MSG_OBSERVATIONS, &bytes[..bytes.len() - 1])
                    .is_err()
            );
        }
    }
}
