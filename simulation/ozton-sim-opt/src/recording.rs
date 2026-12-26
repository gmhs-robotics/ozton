//! Adapt live world observations to the same OZLOG records as other sources.
use std::time::Duration;

use ozton_log::{
    self as wire, JointPosition, JointSource, JointUnit, PoseMethod, RobotPose, Value,
};
use ozton_sim_core::{
    ScoreRecord, TruthSnapshot, WireJoint, WirePiece,
    protocol::{DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH},
};

mod clock;
mod power;
pub use power::encode_hardware;
mod snapshot;
pub use clock::SimulationClock;
pub use snapshot::SnapshotEncoder;

pub const PHYSICS_STREAM: wire::StreamId = 1;

pub const SIM_POSE_STREAM: &str = "ROBOT_POSE [source=simulation]";
pub use wire::observation::{
    BODY_POSES, DISPLAY_FRAME, FIELD_OBJECTS, FIELD_SCORE, RECORDING_CHUNK_BYTES,
};
pub const MAX_DISPLAY_CHUNKS: usize =
    (5 + 3 * DISPLAY_WIDTH as usize * DISPLAY_LCD_HEIGHT as usize).div_ceil(RECORDING_CHUNK_BYTES);

pub fn encode_display_frames(
    out: &mut Vec<u8>,
    time_us: u64,
    display: &[u8],
) -> std::io::Result<()> {
    if display.len().div_ceil(RECORDING_CHUNK_BYTES) > MAX_DISPLAY_CHUNKS {
        out.clear();
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "invalid display size",
        ));
    }
    encode_chunked_frame(out, DISPLAY_FRAME, time_us, display)
}

pub fn encode_chunked_frame(
    out: &mut Vec<u8>,
    kind: &str,
    time_us: u64,
    payload: &[u8],
) -> std::io::Result<()> {
    wire::observation::encode_in(PHYSICS_STREAM, out, kind, time_us, payload)
}

pub fn decode_display_chunks<'a>(
    chunks: impl IntoIterator<Item = &'a [u8]>,
) -> Option<(u16, u16, Vec<u8>)> {
    wire::display::decode_display_rgba(&decode_chunks(chunks)?)
}

pub fn decode_chunks<'a>(chunks: impl IntoIterator<Item = &'a [u8]>) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    for chunk in chunks {
        if chunk.len() > RECORDING_CHUNK_BYTES {
            return None;
        }
        bytes.extend_from_slice(chunk);
    }
    Some(bytes)
}

pub fn encode_truth_frame(out: &mut Vec<u8>, snap: &TruthSnapshot) -> std::io::Result<()> {
    out.clear();
    let lcd = snap
        .screen_plane
        .and_then(|p| serde_json::to_string(&p).ok());
    let mut fields = Vec::with_capacity(20);
    fields.extend([
        ("z_m", Value::measurement(snap.z_m)),
        ("pitch_rad", Value::measurement(snap.pitch_rad)),
        ("roll_rad", Value::measurement(snap.roll_rad)),
        ("vx_mps", Value::measurement(snap.vx_mps)),
        ("vy_mps", Value::measurement(snap.vy_mps)),
        ("omega_radps", Value::measurement(snap.omega_radps)),
        ("slip_left_mps", Value::measurement(snap.slip_left_mps)),
        ("slip_right_mps", Value::measurement(snap.slip_right_mps)),
        ("colliding", Value::Bool(snap.colliding)),
    ]);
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

pub fn encode_joints_frame(
    out: &mut Vec<u8>,
    time_us: u64,
    joints: &[WireJoint],
) -> std::io::Result<()> {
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

pub fn encode_pieces_frame(
    out: &mut Vec<u8>,
    time_us: u64,
    pieces: &[WirePiece],
) -> std::io::Result<()> {
    encode_chunked_frame(
        out,
        FIELD_OBJECTS,
        time_us,
        &WirePiece::encode_batch(pieces),
    )
}

pub fn encode_score_frame(
    out: &mut Vec<u8>,
    time_us: u64,
    score: &ScoreRecord,
) -> std::io::Result<()> {
    encode_chunked_frame(out, FIELD_SCORE, time_us, &serde_json::to_vec(score)?)
}
