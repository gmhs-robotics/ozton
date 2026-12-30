//! Adapt live world observations to the same OZLOG records as other sources.
use std::time::Duration;

use ozton_log::{
    self as wire, JointPosition, JointSource, JointUnit, PoseMethod, RobotPose, Value,
};

use crate::{
    ScoreRecord, TruthSnapshot, WireJoint,
    protocol::{DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH},
};

mod power;
mod scene;
pub use scene::{SceneEncoder, SceneFrame};
pub(crate) mod receive;
mod snapshot;
pub use receive::SceneDecoder;

pub const PHYSICS_STREAM: wire::StreamId = 1;

pub use wire::observation::{
    BODY_POSES, DISPLAY_FRAME, FIELD_OBJECTS, FIELD_SCORE, RECORDING_CHUNK_BYTES,
};
pub const MAX_DISPLAY_CHUNKS: usize =
    (5 + 3 * DISPLAY_WIDTH as usize * DISPLAY_LCD_HEIGHT as usize).div_ceil(RECORDING_CHUNK_BYTES);

fn encode_display_frames(out: &mut Vec<u8>, time_us: u64, display: &[u8]) -> std::io::Result<()> {
    if display.len().div_ceil(RECORDING_CHUNK_BYTES) > MAX_DISPLAY_CHUNKS {
        out.clear();
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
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
) -> std::io::Result<()> {
    wire::observation::encode_in(PHYSICS_STREAM, out, kind, time_us, payload)
}

pub(crate) fn encode_truth_frame(out: &mut Vec<u8>, snap: &TruthSnapshot) -> std::io::Result<()> {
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

fn encode_joints_frame(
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

fn encode_score_frame(out: &mut Vec<u8>, time_us: u64, score: &ScoreRecord) -> std::io::Result<()> {
    encode_chunked_frame(out, FIELD_SCORE, time_us, &serde_json::to_vec(score)?)
}
