//! Shared simulation recording format for headless and desktop runs.
use std::time::Duration;

use base64::{Engine, engine::general_purpose::STANDARD};
use ozton_diagnostics::wire::{self, JointPosition, JointSource, JointUnit, Value};
use ozton_sim_core::{
    ScoreBreakdown, TruthSnapshot, WireJoint, WirePiece,
    protocol::{DISPLAY_HEIGHT, DISPLAY_WIDTH},
};

pub const SIM_POSE_STREAM: &str = "ROBOT_POSE [source=simulation]";
pub const KIND_SIM_PIECES: &str = "SIM_PIECES";
pub const KIND_SIM_SCORE: &str = "SIM_SCORE";
pub const KIND_SIM_DISPLAY: &str = "SIM_DISPLAY";
pub const KIND_SIM_BODIES: &str = "SIM_BODIES";

// Base64 leaves ample room for the event header and metadata in a 4096-byte packet.
pub const RECORDING_CHUNK_BYTES: usize = 2_880;
pub const MAX_DISPLAY_CHUNKS: usize =
    (5 + 3 * DISPLAY_WIDTH as usize * DISPLAY_HEIGHT as usize).div_ceil(RECORDING_CHUNK_BYTES);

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
    encode_chunked_frame(out, KIND_SIM_DISPLAY, time_us, display)
}

pub fn encode_chunked_frame(
    out: &mut Vec<u8>,
    kind: &str,
    time_us: u64,
    payload: &[u8],
) -> std::io::Result<()> {
    out.clear();
    let chunks = payload.chunks(RECORDING_CHUNK_BYTES);
    let count = chunks.len();
    if count == 0 {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "empty simulation frame",
        ));
    }
    // wire::encode rewrites its buffer, so append each packet to the capture separately.
    let mut packet = Vec::new();
    for (i, chunk) in chunks.enumerate() {
        let b64 = STANDARD.encode(chunk);
        wire::encode(
            &mut packet,
            kind,
            Some(Duration::from_micros(time_us)),
            [
                ("chunk", Value::Unsigned(i as u64)),
                ("chunks", Value::Unsigned(count as u64)),
                ("b64", Value::Text(&b64)),
            ],
        )?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}

pub fn decode_display_chunks<'a>(
    chunks: impl IntoIterator<Item = &'a str>,
) -> Option<(u16, u16, Vec<u8>)> {
    ozton_sim_core::protocol::decode_display_rgba(&decode_chunks(chunks)?)
}

pub fn decode_chunks<'a>(chunks: impl IntoIterator<Item = &'a str>) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    for chunk in chunks {
        if chunk.len() > RECORDING_CHUNK_BYTES * 4 / 3 {
            return None;
        }
        STANDARD.decode_vec(chunk, &mut bytes).ok()?;
    }
    Some(bytes)
}

/// Write the format header and the simulation's clock declaration.
pub fn write_header(mut file: impl std::io::Write) -> std::io::Result<usize> {
    let mut packet = Vec::new();
    wire::encode(
        &mut packet,
        "RECORDING_SOURCE",
        None,
        [
            ("source", Value::Text("simulation")),
            ("clock", Value::Text("simulation_elapsed_microseconds")),
        ],
    )?;
    file.write_all(wire::FILE_HEADER)?;
    file.write_all(&packet)?;
    Ok(wire::FILE_HEADER.len() + packet.len())
}

pub fn encode_truth_frame(out: &mut Vec<u8>, snap: &TruthSnapshot) -> std::io::Result<()> {
    out.clear();
    let lcd = snap
        .screen_plane
        .and_then(|p| serde_json::to_string(&p).ok());
    let mut fields = Vec::with_capacity(20);
    fields.extend([
        ("source", Value::Text("simulation")),
        ("x_m", Value::measurement(snap.x_m)),
        ("y_m", Value::measurement(snap.y_m)),
        ("z_m", Value::measurement(snap.z_m)),
        ("heading_rad", Value::measurement(snap.heading_rad)),
        ("pitch_rad", Value::measurement(snap.pitch_rad)),
        ("roll_rad", Value::measurement(snap.roll_rad)),
        ("vx_mps", Value::measurement(snap.vx_mps)),
        ("vy_mps", Value::measurement(snap.vy_mps)),
        ("omega_radps", Value::measurement(snap.omega_radps)),
        ("slip_left_mps", Value::measurement(snap.slip_left_mps)),
        ("slip_right_mps", Value::measurement(snap.slip_right_mps)),
        ("colliding", Value::Bool(snap.colliding)),
        ("comp_status", Value::Unsigned(u64::from(snap.comp_status))),
        ("lift_deg", Value::measurement(snap.lift_deg)),
        ("pivot_deg", Value::measurement(snap.pivot_deg)),
        ("battery_v", Value::measurement(snap.battery_v)),
        (
            "battery_current_a",
            Value::measurement(snap.battery_current_a),
        ),
        ("pneumatic_psi", Value::measurement(snap.pneumatic_psi)),
    ]);
    if let Some(lcd) = &lcd {
        fields.push(("screen_plane", Value::Text(lcd)));
    }
    wire::encode(
        out,
        "ROBOT_POSE",
        Some(Duration::from_micros(snap.time_us)),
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
            source: JointSource::Simulation,
            name: &joint.id,
            unit: if joint.is_prismatic {
                JointUnit::Metres
            } else {
                JointUnit::Radians
            },
            position: joint.position,
            velocity: Some(joint.velocity),
        }
        .encode(&mut packet, at)?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}

pub fn encode_pieces_frame(
    out: &mut Vec<u8>,
    time_us: u64,
    pieces: &[WirePiece],
) -> std::io::Result<()> {
    out.clear();
    let raw = WirePiece::encode_batch(pieces);
    let b64 = STANDARD.encode(raw);
    if b64.len() > 3950 {
        return Ok(());
    }
    wire::encode(
        out,
        KIND_SIM_PIECES,
        Some(Duration::from_micros(time_us)),
        [("b64", Value::Text(&b64))],
    )
}

pub fn encode_score_frame(
    out: &mut Vec<u8>,
    time_us: u64,
    score: &ScoreBreakdown,
) -> std::io::Result<()> {
    out.clear();
    let json = serde_json::to_string(score).unwrap_or_else(|_| "{}".into());
    if json.len() > 3800 {
        return Ok(());
    }
    wire::encode(
        out,
        KIND_SIM_SCORE,
        Some(Duration::from_micros(time_us)),
        [("json", Value::Text(&json))],
    )
}

pub fn decode_pieces(text: &str) -> Option<Vec<WirePiece>> {
    let bytes = STANDARD.decode(text).ok()?;
    Some(WirePiece::decode_batch(&bytes))
}
