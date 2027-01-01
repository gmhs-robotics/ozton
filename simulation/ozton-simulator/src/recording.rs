//! Adapt live world observations to the same OZLOG records as other sources.
use std::{io, time::Duration};

use ozton_log::{
    self as wire, CompetitionSource, CompetitionStatus, JointPosition, JointSource, JointUnit,
    PoseMethod, RobotPose, Value, competition::MatchStage, encode_in,
};
pub use wire::observation::{
    BODY_POSES, DISPLAY_FRAME, FIELD_OBJECTS, FIELD_SCORE, RECORDING_CHUNK_BYTES,
};

use crate::{
    ScoreRecord, SimHardwareStats, TruthSnapshot, WireJoint,
    protocol::{DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH},
};

pub const PHYSICS_STREAM: wire::StreamId = 1;

pub const MAX_DISPLAY_CHUNKS: usize =
    (5 + 3 * DISPLAY_WIDTH as usize * DISPLAY_LCD_HEIGHT as usize).div_ceil(RECORDING_CHUNK_BYTES);

fn encode_display_frames(out: &mut Vec<u8>, time_us: u64, display: &[u8]) -> io::Result<()> {
    if display.len().div_ceil(RECORDING_CHUNK_BYTES) > MAX_DISPLAY_CHUNKS {
        out.clear();
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid display size",
        ));
    }
    encode_chunked_frame(out, DISPLAY_FRAME, time_us, display)
}

fn encode_chunked_frame(
    out: &mut Vec<u8>,
    kind: &str,
    time_us: u64,
    payload: &[u8],
) -> io::Result<()> {
    wire::observation::encode_in(PHYSICS_STREAM, out, kind, time_us, payload)
}

pub(crate) fn encode_truth_frame(out: &mut Vec<u8>, snap: &TruthSnapshot) -> io::Result<()> {
    out.clear();
    let lcd = snap
        .screen_plane
        .as_ref()
        .map(serde_json::to_string)
        .transpose()?;
    let mut fields = Vec::with_capacity(20);
    fields.extend([
        ("z_m", Value::Number(snap.z_m)),
        ("pitch_rad", Value::Number(snap.pitch_rad)),
        ("roll_rad", Value::Number(snap.roll_rad)),
        ("vx_mps", Value::Number(snap.vx_mps)),
        ("vy_mps", Value::Number(snap.vy_mps)),
        ("omega_radps", Value::Number(snap.omega_radps)),
        ("slip_left_mps", Value::Number(snap.slip_left_mps)),
        ("slip_right_mps", Value::Number(snap.slip_right_mps)),
        ("colliding", Value::Bool(snap.colliding)),
        (
            "comp_status",
            Value::Unsigned(u64::from(snap.competition.flags)),
        ),
    ]);
    fields.extend(
        snap.competition
            .clock
            .into_iter()
            .flat_map(ozton_log::competition::MatchClock::fields),
    );
    if let Some(lcd) = &lcd {
        fields.push(("screen_plane", Value::Text(lcd)));
    }
    RobotPose::new(PoseMethod::Truth, [snap.x_m, snap.y_m, snap.heading_rad]).encode_in(
        out,
        PHYSICS_STREAM,
        Duration::from_micros(snap.time_us),
        fields,
    )
}

fn encode_joints_frame(out: &mut Vec<u8>, time_us: u64, joints: &[WireJoint]) -> io::Result<()> {
    out.clear();
    let at = Duration::from_micros(time_us);
    let mut packet = Vec::new();
    for joint in joints {
        JointPosition {
            source: JointSource::Reference,
            name: &joint.id,
            unit: if joint.is_prismatic {
                JointUnit::Metres
            } else {
                JointUnit::Radians
            },
            position: joint.position,
            velocity: Some(joint.velocity),
        }
        .encode_in(&mut packet, PHYSICS_STREAM, at)?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}

fn encode_score_frame(out: &mut Vec<u8>, time_us: u64, score: &ScoreRecord) -> io::Result<()> {
    encode_chunked_frame(out, FIELD_SCORE, time_us, &serde_json::to_vec(score)?)
}

fn encode_hardware(out: &mut Vec<u8>, stats: &SimHardwareStats) -> io::Result<()> {
    let at = Some(Duration::from_micros(stats.time_us));
    encode_in(
        out,
        PHYSICS_STREAM,
        "POWER_STATE",
        at,
        [
            ("energy_wh", Value::Number(stats.battery_energy_wh)),
            ("depleted", Value::Bool(stats.battery_dead)),
            ("brain_powered", Value::Bool(stats.brain_powered)),
        ],
    )?;
    let mut packet = Vec::new();
    for (name, cable) in &stats.cables {
        let derailed = serde_json::to_string(&cable.derailed)?;
        let measurements = (!cable.unresolved).then_some([
            ("path_m", Value::Number(cable.path_m)),
            ("slack_m", Value::Number(cable.slack_m)),
            ("tension_n", Value::Number(cable.tension_n)),
        ]);
        encode_in(
            &mut packet,
            PHYSICS_STREAM,
            "CABLE_STATE",
            at,
            [
                ("name", Value::Text(name)),
                ("broken", Value::Bool(cable.broken)),
                ("unresolved", Value::Bool(cable.unresolved)),
                ("derailed", Value::Text(&derailed)),
            ]
            .into_iter()
            .chain(measurements.into_iter().flatten()),
        )?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}

fn decode_hardware(
    packets: &[ozton_log::Packet],
    fidelity: Option<crate::SimFidelity>,
) -> Option<SimHardwareStats> {
    let (power, rest) = packets.split_first()?;
    let mut stats = SimHardwareStats {
        time_us: power.micros()?,
        ..Default::default()
    };
    let Value::Bool(dead) = receive::field(power, "depleted")? else {
        return None;
    };
    let Value::Bool(powered) = receive::field(power, "brain_powered")? else {
        return None;
    };
    stats.battery_dead = dead;
    stats.brain_powered = powered;
    stats.battery_energy_wh = receive::field(power, "energy_wh")?.as_number()?;
    let mut settings = fidelity;
    let mut performance = false;
    for p in rest {
        let number = |name| receive::field(p, name)?.as_number();
        match p.kind() {
            "CABLE_STATE" => {
                let Value::Text(name) = receive::field(p, "name")? else {
                    return None;
                };
                let Value::Bool(unresolved) = receive::field(p, "unresolved")? else {
                    return None;
                };
                let Value::Bool(broken) = receive::field(p, "broken")? else {
                    return None;
                };
                let Value::Text(derailed) = receive::field(p, "derailed")? else {
                    return None;
                };
                let cable = stats.cables.entry(name.to_owned()).or_default();
                cable.broken = broken;
                cable.unresolved = unresolved;
                cable.derailed = serde_json::from_str(derailed).ok()?;
                if !unresolved {
                    cable.path_m = number("path_m")?;
                    cable.slack_m = number("slack_m")?;
                    cable.tension_n = number("tension_n")?;
                }
            }
            "SIM_PERFORMANCE" => {
                let Value::Unsigned(memory) = receive::field(p, "memory_rss_kib")? else {
                    return None;
                };
                stats.memory_rss_kib = memory;
                stats.cpu_usage_pct = number("cpu_usage_pct")? as f32;
                stats.sim_step_us = number("sim_step_us")? as f32;
                stats.realtime_ratio = number("realtime_ratio")? as f32;
                performance = true;
            }
            "SIM_SETTINGS" => {
                let Value::Text(json) = receive::field(p, "fidelity")? else {
                    return None;
                };
                settings = Some(serde_json::from_str(json).ok()?);
            }
            _ => {}
        }
    }
    stats.fidelity = settings?;
    performance.then_some(stats)
}

/// Encode the pose on every sample and competition status only on changes.
#[derive(Default)]
struct SnapshotEncoder {
    last_status: Option<(u32, Option<MatchStage>)>,
    status_packet: Vec<u8>,
}

impl SnapshotEncoder {
    fn encode(&mut self, out: &mut Vec<u8>, snapshot: &TruthSnapshot) -> io::Result<()> {
        encode_truth_frame(out, snapshot)?;
        let state = snapshot.competition;
        let status = (state.flags, state.clock.map(|clock| clock.stage));
        if self.last_status != Some(status) {
            ozton_log::encode_in(
                &mut self.status_packet,
                PHYSICS_STREAM,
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

/// Decode once so capture and live consumers see the same sample.
pub enum SceneFrame<'a> {
    Truth(TruthSnapshot),
    Hardware(SimHardwareStats),
    Score(ScoreRecord),
    Pieces(&'a [u8]),
    Bodies(&'a [u8]),
    JointPositions(&'a [WireJoint]),
    Display(&'a [u8]),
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
                encode_hardware(out, stats)?;
                let mut packet = Vec::new();
                ozton_log::encode_in(
                    &mut packet,
                    PHYSICS_STREAM,
                    "SIM_PERFORMANCE",
                    Some(Duration::from_micros(stats.time_us)),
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
                        PHYSICS_STREAM,
                        "SIM_SETTINGS",
                        Some(Duration::from_micros(stats.time_us)),
                        [
                            ("quality", ozton_log::Value::Text(stats.fidelity.name())),
                            ("fidelity", ozton_log::Value::Text(&json)),
                        ],
                    )?;
                    out.extend_from_slice(&packet);
                    self.fidelity = Some(stats.fidelity);
                }
            }
            SceneFrame::Score(score) => encode_score_frame(out, self.time_us, score)?,
            SceneFrame::Pieces(body) => {
                encode_chunked_frame(out, FIELD_OBJECTS, self.time_us, body)?
            }
            SceneFrame::Bodies(body) => encode_chunked_frame(out, BODY_POSES, self.time_us, body)?,
            SceneFrame::JointPositions(joints) => encode_joints_frame(out, self.time_us, joints)?,
            SceneFrame::Display(body) => encode_display_frames(out, self.time_us, body)?,
        }
        Ok(out)
    }
}

pub use receive::SceneDecoder;

pub(crate) mod receive {
    //! Project only the live state needed by IPC consumers. Forward the original
    //! records to capture, including unrecognized kinds and diagnostic fields.
    use std::io;

    use ozton_log::{Decoder, Packet, PoseMethod, Value};

    use super::{FIELD_SCORE, PHYSICS_STREAM, SceneFrame, decode_hardware};
    use crate::{ScoreRecord, SimFidelity, TruthSnapshot, protocol::MSG_OBSERVATIONS};

    #[derive(Default)]
    pub struct SceneDecoder {
        fidelity: Option<SimFidelity>,
    }

    pub struct Group<'a> {
        pub records: &'a [u8],
        pub frame: Option<SceneFrame<'a>>,
    }

    impl SceneDecoder {
        pub fn receive<'a>(
            &'a mut self,
            kind: u8,
            body: &'a [u8],
        ) -> io::Result<Option<Group<'a>>> {
            if kind != MSG_OBSERVATIONS {
                return Ok(None);
            }
            let invalid =
                || io::Error::new(io::ErrorKind::InvalidData, "invalid simulator OZLOG group");
            let packets = packets(body).ok_or_else(invalid)?;
            let first = packets.first().ok_or_else(invalid)?;
            let frame = match first.kind() {
                "ROBOT_POSE" => Some(SceneFrame::Truth(truth(first).ok_or_else(invalid)?)),
                FIELD_SCORE => {
                    let bytes = chunks(&packets, FIELD_SCORE).ok_or_else(invalid)?;
                    Some(SceneFrame::Score(
                        ScoreRecord::decode(&bytes).ok_or_else(invalid)?,
                    ))
                }
                "POWER_STATE" => {
                    let stats = decode_hardware(&packets, self.fidelity).ok_or_else(invalid)?;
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::MSG_OBSERVATIONS;

    #[test]
    fn unresolved_samples_do_not_record_stale_measurements() {
        let mut stats = SimHardwareStats::default();
        let cable = stats.cables.entry("lift".into()).or_default();
        cable.path_m = 0.5;
        cable.unresolved = true;
        let mut bytes = Vec::new();
        encode_hardware(&mut bytes, &stats).unwrap();
        let mut decoder = ozton_log::Decoder::default();
        decoder.push(&bytes);
        let sample = decoder.find(|p| p.kind() == "CABLE_STATE").unwrap();
        let fields: std::collections::BTreeMap<_, _> = sample.fields().collect();
        assert_eq!(fields["unresolved"], Value::Bool(true));
        assert_eq!(fields["broken"], Value::Bool(false));
        for key in ["path_m", "slack_m", "tension_n"] {
            assert!(!fields.contains_key(key));
        }
    }

    #[test]
    fn score_groups_preserve_all_chunks_and_the_original_archive_bytes() {
        let mut send = SceneEncoder::default();
        let mut receive = SceneDecoder::default();
        let score = ScoreRecord {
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
        let first = receive::packets(bytes).unwrap().remove(0);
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
                fidelity: crate::SimFidelity::ultra(),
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
            assert_eq!(stats.fidelity, crate::SimFidelity::ultra());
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
                encoder
                    .encode(&SceneFrame::Truth(TruthSnapshot {
                        time_us,
                        ..Default::default()
                    }))
                    .unwrap();
            }
            for (frame, expected) in [
                (SceneFrame::Bodies(&[1, 2]), BODY_POSES),
                (SceneFrame::Pieces(&[1, 2]), FIELD_OBJECTS),
            ] {
                decoder.push(encoder.encode(&frame).unwrap());
                let packet = decoder.next().unwrap();
                assert_eq!(packet.kind(), expected);
                assert_eq!(packet.micros(), Some(time_us));
                assert!(decoder.next().is_none());
            }
        }
    }
}
