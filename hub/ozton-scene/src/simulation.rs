//! Unified binary event codec and time-indexed queries for simulation records
//! (`ROBOT_POSE`, `JOINT_POSITION`, `SIM_PIECES`, `SIM_SCORE`) stored in the standard
//! `ozton-log` binary `.log` format.
//!
//! Because USB, Replay, and Simulation all share the same binary event stream,
//! scrubbing live simulations or replaying saved simulation `.log` files uses
//! one identical decoding and 3D rendering pipeline.

use glam::{Mat4, Vec3, vec3};
use ozton_analysis::log::{Row, Session};
use ozton_sim_core::{
    ScoreRecord,
    protocol::{BodyPose, ScreenPlane, TruthSnapshot},
};
pub use ozton_sim_opt::recording::*;

use crate::field::Piece as DynamicPiece;
#[derive(Clone, Copy, Debug, Default)]
pub struct TruthPose3D {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub heading: f32,
    pub pitch: f32,
    pub roll: f32,
}

impl From<TruthSnapshot> for TruthPose3D {
    fn from(snapshot: TruthSnapshot) -> Self {
        Self {
            x: snapshot.x_m as f32,
            y: snapshot.y_m as f32,
            z: snapshot.z_m as f32,
            heading: snapshot.heading_rad as f32,
            pitch: snapshot.pitch_rad as f32,
            roll: snapshot.roll_rad as f32,
        }
    }
}

impl TruthPose3D {
    pub fn world_transform(self) -> Mat4 {
        // Rapier is Z-up with +Y forward. The viewport is Y-up with -Z forward.
        Mat4::from_translation(vec3(self.x, self.z, -self.y))
            * Mat4::from_rotation_y(self.heading)
            * Mat4::from_rotation_z(-self.pitch)
            * Mat4::from_rotation_x(self.roll)
    }

    pub fn at_world(self, world: Mat4, right: f32, forward: f32, height: f32) -> Vec3 {
        world.transform_point3(vec3(right, height, -forward))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SessionTruth {
    pub pose: TruthPose3D,
    pub v_right_mps: f32,
    pub v_fwd_mps: f32,
    pub omega_radps: f32,
    pub slip_left_mps: f32,
    pub slip_right_mps: f32,
    pub colliding: bool,
}

fn read_truth_row(r: &Row) -> Option<SessionTruth> {
    let pose = r.robot_pose()?;
    Some(SessionTruth {
        pose: TruthPose3D {
            x: pose.x_m as f32,
            y: pose.y_m as f32,
            z: r.num("z_m").unwrap_or(0.0) as f32,
            heading: pose.heading_rad as f32,
            pitch: r.num("pitch_rad").unwrap_or(0.0) as f32,
            roll: r.num("roll_rad").unwrap_or(0.0) as f32,
        },
        v_right_mps: r.num("vx_mps").unwrap_or(0.0) as f32,
        v_fwd_mps: r.num("vy_mps").unwrap_or(0.0) as f32,
        omega_radps: r.num("omega_radps").unwrap_or(0.0) as f32,
        slip_left_mps: r.num("slip_left_mps").unwrap_or(0.0) as f32,
        slip_right_mps: r.num("slip_right_mps").unwrap_or(0.0) as f32,
        colliding: r.text("colliding") == "true" || r.num("colliding").is_some_and(|v| v > 0.5),
    })
}

/// Interpolated 3D simulator truth at timestamp `t` (works for both live Simulation and saved Replay!).
pub fn sim_truth_at(s: &Session, t: f64) -> Option<SessionTruth> {
    let indices = s.streams.get(SIM_POSE_STREAM)?;
    if indices.is_empty() {
        return None;
    }
    let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
    let before = end.checked_sub(1).and_then(|idx| {
        let row = &s.rows[indices[idx]];
        Some((row.time?, read_truth_row(row)?))
    });
    let after = indices.get(end).and_then(|&i| {
        let row = &s.rows[i];
        Some((row.time?, read_truth_row(row)?))
    });
    match (before, after) {
        (Some((t0, a)), Some((t1, b))) if t1 > t0 + 1e-6 && t1 - t0 < 0.5 => {
            let u = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0) as f32;
            let dh = (b.pose.heading - a.pose.heading + std::f32::consts::PI)
                .rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI;
            Some(SessionTruth {
                pose: TruthPose3D {
                    x: a.pose.x + (b.pose.x - a.pose.x) * u,
                    y: a.pose.y + (b.pose.y - a.pose.y) * u,
                    z: a.pose.z + (b.pose.z - a.pose.z) * u,
                    heading: a.pose.heading + dh * u,
                    pitch: a.pose.pitch + (b.pose.pitch - a.pose.pitch) * u,
                    roll: a.pose.roll + (b.pose.roll - a.pose.roll) * u,
                },
                ..a
            })
        }
        (Some((_, a)), _) => Some(a),
        (None, _) => None,
    }
}

pub fn screen_plane_at(s: &Session, t: f64) -> Option<ScreenPlane> {
    let plane: ScreenPlane =
        serde_json::from_str(s.latest(SIM_POSE_STREAM, t)?.text("screen_plane")).ok()?;
    plane.is_valid().then_some(plane)
}

pub fn display_chunks_at(s: &Session, t: f64) -> Option<Vec<&[u8]>> {
    chunks_at(s, KIND_SIM_DISPLAY, t, MAX_DISPLAY_CHUNKS)
}

pub fn sim_bodies_at(s: &Session, t: f64) -> Option<std::collections::BTreeMap<String, BodyPose>> {
    let chunks = chunks_at(s, KIND_SIM_BODIES, t, usize::MAX)?;
    serde_json::from_slice(&decode_chunks(chunks)?).ok()
}

fn chunks_at<'a>(s: &'a Session, kind: &str, t: f64, max: usize) -> Option<Vec<&'a [u8]>> {
    let indices = s.streams.get(kind)?;
    let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|time| time <= t));
    let last = &s.rows[*indices.get(end.checked_sub(1)?)?];
    let count = last.num("chunks")? as usize;
    if !(1..=max).contains(&count) {
        return None;
    }
    indices
        .get(end.checked_sub(count)?..end)?
        .iter()
        .enumerate()
        .map(|(i, &row)| {
            let row = &s.rows[row];
            let same_batch = row.timestamp_us == last.timestamp_us
                && row.stream_id == last.stream_id
                && row.num("chunk") == Some(i as f64)
                && row.num("chunks") == Some(count as f64);
            same_batch.then(|| row.bytes("payload")).flatten()
        })
        .collect()
}

pub fn sim_pieces_at(s: &Session, t: f64) -> Option<Vec<DynamicPiece>> {
    let chunks = chunks_at(s, KIND_SIM_PIECES, t, usize::MAX)?;
    let list = ozton_sim_core::WirePiece::decode_batch(&decode_chunks(chunks)?);
    if list.is_empty() {
        return None;
    }
    Some(pieces_from_wire(&list))
}

pub fn pieces_from_wire(list: &[ozton_sim_core::WirePiece]) -> Vec<DynamicPiece> {
    list.iter()
        .enumerate()
        .filter(|(_, p)| p.active)
        .map(|(index, p)| DynamicPiece {
            index,
            kind_code: p.kind_code,
            variant: p.variant,
            x_m: p.x_m,
            y_m: p.y_m,
            z_m: p.z_m,
            q: p.quat_mq,
        })
        .collect()
}

pub fn sim_score_at(s: &Session, t: f64) -> Option<ScoreRecord> {
    let chunks = chunks_at(s, KIND_SIM_SCORE, t, usize::MAX)?;
    ScoreRecord::decode(&decode_chunks(chunks)?)
}
