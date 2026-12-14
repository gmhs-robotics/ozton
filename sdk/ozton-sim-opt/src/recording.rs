//! Shared simulation recording format for headless and desktop runs.
use std::time::Duration;

use base64::{Engine, engine::general_purpose::STANDARD};
use ozton_diagnostics::wire::{self, Value};
use ozton_sim_core::{ScoreBreakdown, TruthSnapshot, WireJoint, WirePiece};

pub const KIND_SIM_TRUTH: &str = "SIM_TRUTH";
pub const KIND_SIM_JOINTS: &str = "SIM_JOINTS";
pub const KIND_SIM_PIECES: &str = "SIM_PIECES";
pub const KIND_SIM_SCORE: &str = "SIM_SCORE";

pub fn encode_truth_frame(out: &mut Vec<u8>, snap: &TruthSnapshot) -> std::io::Result<()> {
    out.clear();
    wire::encode(
        out,
        KIND_SIM_TRUTH,
        Some(Duration::from_micros(snap.time_us)),
        [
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
            ("battery_current_a", Value::measurement(snap.battery_current_a)),
            ("pneumatic_psi", Value::measurement(snap.pneumatic_psi)),
        ],
    )
}

pub fn encode_joints_frame(
    out: &mut Vec<u8>,
    time_us: u64,
    joints: &[WireJoint],
) -> std::io::Result<()> {
    out.clear();
    let json = serde_json::to_string(joints).unwrap_or_else(|_| "[]".into());
    if json.len() > 3800 {
        return Ok(());
    }
    wire::encode(
        out,
        KIND_SIM_JOINTS,
        Some(Duration::from_micros(time_us)),
        [("json", Value::Text(&json))],
    )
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
