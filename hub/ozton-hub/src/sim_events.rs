pub use ozton_scene::simulation::*;

use crate::log::Session;
pub fn field_layout(id: &str) -> Option<crate::scene::FieldLayout> {
    use ozton_sim_core::MatchMode;

    use crate::scene::FieldLayout;
    let layout = ozton_sim_core::FieldRegistry::builtin(id)?;
    Some(match layout.mode {
        MatchMode::Practice => FieldLayout::Empty,
        MatchMode::DriverSkills | MatchMode::CodingSkills => FieldLayout::Skills,
        MatchMode::HeadToHead => FieldLayout::Match,
    })
}

/// Older recordings identify their layout only in score frames.
pub fn recorded_layout(session: &Session) -> Option<crate::scene::FieldLayout> {
    session
        .rows
        .iter()
        .take_while(|row| row.time.is_none())
        .find_map(|row| {
            if row.kind == "STREAM_CONTEXT"
                && row.stream_id == PHYSICS_STREAM
                && session.stream_sources.get(&row.stream_id)
                    == Some(&Some(ozton_log::Source::Simulation))
            {
                field_layout(row.text("field"))
            } else {
                None
            }
        })
        .or_else(|| {
            let score = sim_score_at(session, session.duration)?;
            field_layout(&score.field_id)
        })
}

/// Returns a score breakdown only when the active layout matches a scored recording.
pub fn competition_score_at(
    session: &Session,
    t: f64,
    layout: Option<crate::scene::FieldLayout>,
) -> Option<ozton_sim_core::ScoreBreakdown> {
    let score = sim_score_at(session, t)?;
    let recorded = field_layout(&score.field_id)?;
    (recorded != crate::scene::FieldLayout::Empty && layout.is_none_or(|l| l == recorded))
        .then_some(score)
}

#[cfg(test)]
mod tests {
    use ozton_diagnostics::transport::{Receiver, wrap};
    use ozton_log as wire;
    use ozton_sim_core::{ScoreBreakdown, TruthSnapshot, WirePiece, protocol::BodyPose};

    use super::*;
    use crate::log::Row;

    #[test]
    fn perimeter_recording_preserves_its_layout_without_score_frames() {
        let mut bytes = Vec::new();
        SimulationClock::new(None)
            .unwrap()
            .with_field("empty")
            .write_header(&mut bytes)
            .unwrap();
        let mut frame = Vec::new();
        encode_truth_frame(&mut frame, &TruthSnapshot::default()).unwrap();
        bytes.extend(frame);
        let sessions = crate::log::parse(std::io::Cursor::new(bytes)).unwrap();
        assert_eq!(
            recorded_layout(&sessions[0]),
            Some(crate::scene::FieldLayout::Empty)
        );
        assert!(competition_score_at(&sessions[0], 0., None).is_none());
    }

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
                            rubber_band_loops: if i == 79 && angle > 0. {
                                [(
                                    "pod".into(),
                                    vec![
                                        [0.0, 0.0, 0.1],
                                        [0.02, 0.0, 0.08],
                                        [0.02, 0.01, 0.08],
                                        [0.0, 0.01, 0.1],
                                    ],
                                )]
                                .into()
                            } else {
                                Default::default()
                            },
                            tread_patches: if i == 79 && angle > 0. {
                                vec![ozton_sim_core::protocol::TreadPatch {
                                    occurrence: vec!["roller".into()],
                                    outward: [0., 0., -1.],
                                    plane_m: 0.02,
                                    compression_m: 0.002,
                                }]
                            } else {
                                Vec::new()
                            },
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
        assert!(
            sim_bodies_at(session, 0.04).unwrap()["body_079"]
                .tread_patches
                .is_empty()
        );
        assert_eq!(
            sim_bodies_at(session, 0.15).unwrap()["body_079"].tread_patches[0].compression_m,
            0.002
        );
        assert!(
            sim_bodies_at(session, 0.04).unwrap()["body_079"]
                .rubber_band_loops
                .is_empty()
        );
        assert_eq!(
            sim_bodies_at(session, 0.15).unwrap()["body_079"].rubber_band_loops["pod"][1],
            [0.02, 0.0, 0.08]
        );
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
            ..Default::default()
        };
        let joints = vec![ozton_sim_core::WireJoint {
            id: "lift_joint".into(),
            position: 0.22,
            velocity: 0.1,
            is_prismatic: true,
        }];
        let pieces = vec![
            WirePiece {
                active: false,
                ..Default::default()
            },
            WirePiece {
                kind_code: 1,
                variant: 0,
                active: true,
                moved: true,
                x_m: 0.6,
                y_m: 0.6,
                z_m: 0.0825,
                quat_mq: [0.0, 0.0, 0.0, 1.0],
            },
        ];
        let score = ScoreBreakdown {
            field_id: "empty".into(),
            blue_score: 18,
            ..Default::default()
        };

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

        let sample = session
            .latest("JOINT_POSITION [source=simulation name=lift_joint]", 0.0)
            .expect("joint decoded from .log");
        assert!(sample.num("position").is_some());

        let ps = sim_pieces_at(session, 0.0).expect("pieces decoded from .log");
        assert_eq!(ps.len(), 1);
        assert!(ps[0].is_cup);
        assert_eq!(ps[0].index, 1);
        let cursor = ozton_scene::replay::Frame::at(session, 0.0);
        assert_eq!(cursor.joints().count(), 1);
        assert!(cursor.robot_relative().is_none());
        assert!(
            ozton_scene::replay::Frame::at(session, -0.1)
                .truth()
                .is_none()
        );

        let sc = sim_score_at(session, 0.0).expect("score decoded from .log");
        assert_eq!(sc.blue_score, 18);
        assert_eq!(
            recorded_layout(session),
            Some(crate::scene::FieldLayout::Empty)
        );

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
        assert!(competition_score_at(&live_session, 0.0, None).is_none());
        assert!(
            competition_score_at(&live_session, 0.0, Some(crate::scene::FieldLayout::Empty)).is_none()
        );
    }

    #[test]
    fn competition_score_at_gates_on_competition_layout() {
        let mut bytes = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        let ov = ScoreBreakdown {
            field_id: "override_match".into(),
            red_score: 12,
            ..Default::default()
        };
        encode_score_frame(&mut frame, 10_000, &ov).unwrap();
        bytes.extend_from_slice(&frame);
        let sessions = crate::log::parse(std::io::Cursor::new(bytes)).unwrap();
        let session = &sessions[0];
        assert!(competition_score_at(session, 0.05, None).is_some());
        assert!(
            competition_score_at(session, 0.05, Some(crate::scene::FieldLayout::Match)).is_some()
        );
        assert!(
            competition_score_at(session, 0.05, Some(crate::scene::FieldLayout::Empty)).is_none()
        );
        assert!(
            competition_score_at(session, 0.05, Some(crate::scene::FieldLayout::Skills)).is_none()
        );
    }
}
