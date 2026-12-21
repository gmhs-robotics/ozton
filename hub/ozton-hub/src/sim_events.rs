//! Unified binary event codec and time-indexed queries for simulation records
//! (`SIM_TRUTH`, `SIM_JOINTS`, `SIM_PIECES`, `SIM_SCORE`) stored in the standard
//! `ozton-diagnostics::wire` binary `.log` format.
//!
//! Because USB, Replay, and Simulation all share the same binary event stream,
//! scrubbing live simulations or replaying saved simulation `.log` files uses
//! one identical decoding and 3D rendering pipeline.

use ozton_sim_core::{protocol::{BodyPose, ScreenPlane}, ScoreBreakdown, WireJoint};
pub use ozton_sim_opt::recording::*;
use crate::{
    log::{Row, Session},
    scene::{DynamicPiece, TruthPose3D},
};

#[derive(Clone, Copy, Debug)]
pub struct SessionTruth {
    pub pose: TruthPose3D,
    pub v_right_mps: f32,
    pub v_fwd_mps: f32,
    pub omega_radps: f32,
    pub slip_left_mps: f32,
    pub slip_right_mps: f32,
    pub colliding: bool,
    pub comp_status: u32,
    pub lift_deg: f32,
    pub pivot_deg: f32,
    pub battery_v: f32,
    pub battery_current_a: f32,
    pub pneumatic_psi: f32,
}

fn read_truth_row(r: &Row) -> Option<SessionTruth> {
    Some(SessionTruth {
        pose: TruthPose3D {
            x: r.num("x_m")? as f32,
            y: r.num("y_m")? as f32,
            z: r.num("z_m").unwrap_or(0.0) as f32,
            heading: r.num("heading_rad")? as f32,
            pitch: r.num("pitch_rad").unwrap_or(0.0) as f32,
            roll: r.num("roll_rad").unwrap_or(0.0) as f32,
        },
        v_right_mps: r.num("vx_mps").unwrap_or(0.0) as f32,
        v_fwd_mps: r.num("vy_mps").unwrap_or(0.0) as f32,
        omega_radps: r.num("omega_radps").unwrap_or(0.0) as f32,
        slip_left_mps: r.num("slip_left_mps").unwrap_or(0.0) as f32,
        slip_right_mps: r.num("slip_right_mps").unwrap_or(0.0) as f32,
        colliding: r.text("colliding") == "true" || r.num("colliding").is_some_and(|v| v > 0.5),
        comp_status: r.num("comp_status").unwrap_or(0.0) as u32,
        lift_deg: r.num("lift_deg").unwrap_or(0.0) as f32,
        pivot_deg: r.num("pivot_deg").unwrap_or(0.0) as f32,
        battery_v: r.num("battery_v").unwrap_or(12.8) as f32,
        battery_current_a: r.num("battery_current_a").unwrap_or(0.0) as f32,
        pneumatic_psi: r.num("pneumatic_psi").unwrap_or(0.0) as f32,
    })
}

/// Interpolated 3D simulator truth at timestamp `t` (works for both live Simulation and saved Replay!).
pub fn sim_truth_at(s: &Session, t: f64) -> Option<SessionTruth> {
    let indices = s.streams.get(KIND_SIM_TRUTH)?;
    if indices.is_empty() {
        return None;
    }
    let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
    let before = end
        .checked_sub(1)
        .and_then(|idx| {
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
                .rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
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
        (None, Some((_, b))) => Some(b),
        (None, None) => None,
    }
}

pub fn screen_plane_at(s: &Session, t: f64) -> Option<ScreenPlane> {
    let plane: ScreenPlane =
        serde_json::from_str(s.latest(KIND_SIM_TRUTH, t)?.text("screen_plane")).ok()?;
    plane.is_valid().then_some(plane)
}

pub fn display_chunks_at(s: &Session, t: f64) -> Option<Vec<&str>> {
    chunks_at(s, KIND_SIM_DISPLAY, t, MAX_DISPLAY_CHUNKS)
}

pub fn sim_bodies_at(s: &Session, t: f64) -> Option<std::collections::BTreeMap<String, BodyPose>> {
    let chunks = chunks_at(s, KIND_SIM_BODIES, t, usize::MAX)?;
    serde_json::from_slice(&decode_chunks(chunks)?).ok()
}

fn chunks_at<'a>(s: &'a Session, kind: &str, t: f64, max: usize) -> Option<Vec<&'a str>> {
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
            (row.timestamp_us == last.timestamp_us
                && row.num("chunk") == Some(i as f64)
                && row.num("chunks") == Some(count as f64))
            .then(|| row.text("b64"))
        })
        .collect()
}

/// Truth trajectory polyline extracted directly from `SIM_TRUTH` rows up to `t` (or full if `future`).
pub fn sim_trail(s: &Session, t: f64, future: bool) -> Vec<[f32; 3]> {
    let Some(indices) = s.streams.get(KIND_SIM_TRUTH) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut last: Option<[f32; 2]> = None;
    for &i in indices {
        let row = &s.rows[i];
        if !future && row.time.is_some_and(|rt| rt > t) {
            break;
        }
        if let (Some(x), Some(y), Some(h)) = (
            row.num("x_m"),
            row.num("y_m"),
            row.num("heading_rad"),
        ) {
            let pt = [x as f32, y as f32];
            if last.is_none_or(|[lx, ly]| (pt[0] - lx).hypot(pt[1] - ly) >= 0.012) {
                last = Some(pt);
                out.push([pt[0], pt[1], h as f32]);
            }
        }
    }
    out
}

pub fn sim_joints_at(s: &Session, t: f64) -> Option<Vec<WireJoint>> {
    let row = s.latest(KIND_SIM_JOINTS, t)?;
    let text = row.fields.get("json")?;
    serde_json::from_str(text).ok()
}

pub fn sim_pieces_at(s: &Session, t: f64) -> Option<Vec<DynamicPiece>> {
    let row = s.latest(KIND_SIM_PIECES, t)?;
    let b64 = row.fields.get("b64")?;
    let list = decode_pieces(b64)?;
    if list.is_empty() {
        return None;
    }
    Some(
        list.into_iter()
            .filter(|p| p.active)
            .map(|p| DynamicPiece {
                is_cup: p.kind_code == 1,
                variant: p.variant,
                x_m: p.x_m,
                y_m: p.y_m,
                z_m: p.z_m,
                q: p.quat_mq,
            })
            .collect(),
    )
}

pub fn sim_score_at(s: &Session, t: f64) -> Option<ScoreBreakdown> {
    let row = s.latest(KIND_SIM_SCORE, t)?;
    let text = row.fields.get("json")?;
    serde_json::from_str(text).ok()
}

#[cfg(test)]
mod tests {
    use ozton_diagnostics::wire::{
        self,
        transport::{wrap, Receiver},
    };
    use ozton_sim_core::{TruthSnapshot, WirePiece};
    use super::*;

    #[test]
    fn body_poses_follow_the_cursor_in_recordings() {
        let mut bytes = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for (time_us, angle) in [(100_000, 0.0_f32), (200_000, 1.0)] {
            // Long IDs and multiple bodies exercise reassembly across packets.
            let poses: std::collections::BTreeMap<_, _> = (0..80)
                .map(|i| {
                    (
                        format!("body_{i:03}"),
                        BodyPose {
                            position_m: [0.0, 0.0, 0.1],
                            rotation_xyzw: [0.0, angle.sin(), 0.0, angle.cos()],
                        },
                    )
                })
                .collect();
            encode_chunked_frame(
                &mut frame,
                KIND_SIM_BODIES,
                time_us,
                &serde_json::to_vec(&poses).unwrap(),
            )
            .unwrap();
            bytes.extend_from_slice(&frame);
        }
        let sessions = crate::log::parse(std::io::Cursor::new(bytes)).unwrap();
        let session = &sessions[0];
        assert_eq!(
            sim_bodies_at(session, 0.04).unwrap()["body_079"].rotation_xyzw,
            [0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(
            sim_bodies_at(session, 0.15).unwrap()["body_079"].rotation_xyzw[1],
            1.0_f32.sin()
        );
    }

    #[test]
    fn display_frames_scrub_from_chunked_recordings() {
        use ozton_sim_core::protocol::encode_display_rgb565;
        let pixels: Vec<_> = (0..4096)
            .map(|i| if i % 2 == 0 { 0xF800 } else { 0x001F })
            .collect();
        let wire_pixels = encode_display_rgb565(64, 64, &pixels);
        let mut log_bytes = wire::FILE_HEADER.to_vec();
        let mut frames = Vec::new();
        encode_truth_frame(
            &mut frames,
            &TruthSnapshot {
                time_us: 100_000,
                ..Default::default()
            },
        )
        .unwrap();
        log_bytes.extend_from_slice(&frames);
        encode_display_frames(&mut frames, 200_000, &wire_pixels).unwrap();
        log_bytes.extend_from_slice(&frames);
        encode_display_frames(
            &mut frames,
            300_000,
            &encode_display_rgb565(1, 1, &[0x07E0]),
        )
        .unwrap();
        log_bytes.extend_from_slice(&frames);
        let sessions = crate::log::parse(std::io::Cursor::new(log_bytes)).unwrap();
        let session = &sessions[0];
        assert!(display_chunks_at(session, 0.05).is_none());
        let chunks = display_chunks_at(session, 0.15).unwrap();
        assert!(chunks.len() > 1);
        let (w, h, rgba) = decode_display_chunks(chunks).unwrap();
        assert_eq!((w, h), (64, 64));
        assert_eq!(&rgba[..8], &[255, 0, 0, 255, 0, 0, 255, 255]);
        let (_, _, rgba) =
            decode_display_chunks(display_chunks_at(session, 0.25).unwrap()).unwrap();
        assert_eq!(rgba, [0, 255, 0, 255]);
    }

    #[test]
    fn unified_sim_binary_frames_roundtrip_into_session() {
        let snap = TruthSnapshot {
            time_us: 250_000,
            x_m: 1.25,
            y_m: -0.45,
            z_m: 0.02,
            heading_rad: 1.57,
            pitch_rad: 0.03,
            roll_rad: -0.02,
            battery_v: 12.6,
            pneumatic_psi: 94.0,
            ..Default::default()
        };
        let joints = vec![WireJoint {
            id: "lift_joint".into(),
            position: 0.22,
            velocity: 0.1,
            is_prismatic: true,
        }];
        let pieces = vec![WirePiece {
            kind_code: 1,
            variant: 0,
            active: true,
            moved: true,
            x_m: 0.6,
            y_m: 0.6,
            z_m: 0.0825,
            quat_mq: [0.0, 0.0, 0.0, 1.0],
        }];
        let mut score = ScoreBreakdown::default();
        score.blue_score = 18;

        // 1. Canonical `.log` file roundtrip (exact Replay path)
        let mut log_bytes = wire::FILE_HEADER.to_vec();
        let mut transport_stream = Vec::new();
        let mut frame = Vec::new();
        let mut envelope = Vec::new();

        encode_truth_frame(&mut frame, &snap).unwrap();
        log_bytes.extend_from_slice(&frame);
        wrap(&frame, &mut envelope);
        transport_stream.extend_from_slice(&envelope);

        encode_joints_frame(&mut frame, 250_000, &joints).unwrap();
        log_bytes.extend_from_slice(&frame);
        wrap(&frame, &mut envelope);
        transport_stream.extend_from_slice(&envelope);

        encode_pieces_frame(&mut frame, 250_000, &pieces).unwrap();
        log_bytes.extend_from_slice(&frame);
        wrap(&frame, &mut envelope);
        transport_stream.extend_from_slice(&envelope);

        encode_score_frame(&mut frame, 250_000, &score).unwrap();
        log_bytes.extend_from_slice(&frame);
        wrap(&frame, &mut envelope);
        transport_stream.extend_from_slice(&envelope);

        let parsed = crate::log::parse(std::io::Cursor::new(&log_bytes)).unwrap();
        assert_eq!(parsed.len(), 1);
        let session = &parsed[0];

        let tr = sim_truth_at(session, 0.0).expect("truth decoded from .log");
        assert!((tr.pose.x - 1.25).abs() < 1e-4);
        assert!((tr.pneumatic_psi - 94.0).abs() < 1e-2);

        let js = sim_joints_at(session, 0.0).expect("joints decoded from .log");
        assert_eq!(js.len(), 1);
        assert_eq!(js[0].id, "lift_joint");

        let ps = sim_pieces_at(session, 0.0).expect("pieces decoded from .log");
        assert_eq!(ps.len(), 1);
        assert!(ps[0].is_cup);

        let sc = sim_score_at(session, 0.0).expect("score decoded from .log");
        assert_eq!(sc.blue_score, 18);

        // 2. Transport Receiver roundtrip (live streaming path)
        let mut rx = Receiver::default();
        let mut rows = Vec::new();
        rx.push(&transport_stream, |pkt| {
            rows.push(Row::from_packet(&pkt, rows.len() + 1));
        });
        assert_eq!(rows.len(), 4);
        let live_session = Session::from_rows(rows, 0);
        assert!(sim_truth_at(&live_session, 0.0).is_some());
        assert!(sim_score_at(&live_session, 0.0).is_some());
    }
}
