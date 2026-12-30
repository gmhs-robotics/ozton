use super::*;

#[test]
fn live_and_replay_agree_on_pose_motion_and_piece_slots() {
    use ozton_simulator::{
        WirePiece,
        protocol::{LiveScene, TruthSnapshot},
    };
    use simulation::{SceneEncoder, SceneFrame};
    let live = LiveScene {
        truth: TruthSnapshot {
            x_m: 0.3,
            y_m: -0.8,
            z_m: 0.11,
            heading_rad: 1.5,
            pitch_rad: 0.2,
            roll_rad: -0.1,
            ..Default::default()
        },
        bodies: BTreeMap::new(),
        pieces: vec![
            WirePiece::default(),
            WirePiece {
                active: true,
                x_m: 1.,
                quat_mq: [0., 0., 0., 1.],
                ..Default::default()
            },
        ],
    };
    let mut encoder = SceneEncoder::default();
    let s = recording(&[
        encoder
            .encode(&SceneFrame::Truth(live.truth))
            .unwrap()
            .to_vec(),
        encoder.encode(&SceneFrame::Bodies(b"{}")).unwrap().to_vec(),
        encoder
            .encode(&SceneFrame::Pieces(&WirePiece::encode_batch(&live.pieces)))
            .unwrap()
            .to_vec(),
    ]);
    let replay = Frame::at(&s, 0.).query().resolve();
    let latest = Query {
        latest: Some(&live),
        ..Default::default()
    }
    .resolve();
    assert_eq!(replay.chassis(false), latest.chassis(false));
    assert_eq!(
        replay.motion.unwrap().value.to_chassis,
        latest.motion.unwrap().value.to_chassis
    );
    let p = replay.pieces.unwrap().value;
    assert_eq!(p.len(), 1);
    assert_eq!(p[0].index, 1);
    assert_eq!(
        p[0].transform(),
        latest.pieces.unwrap().value[0].transform()
    );
}

#[test]
fn moving_fixture_state_survives_missing_pieces_and_is_game_specific() {
    use ozton_game::simulation::field::ScoreBreakdown;
    use simulation::{SceneEncoder, SceneFrame};
    let layout = crate::field::Layout::default();
    let (_, parts) = layout.fixtures().unwrap();
    let mut score = ScoreBreakdown::default();
    let i = parts
        .iter()
        .position(|p| p.part.root == "toggle_bar")
        .unwrap();
    score.toggle_angles_rad.insert(parts[i].key.clone(), 0.42);
    let score: ozton_simulator::ScoreRecord = score.into();
    let mut encoder = SceneEncoder::default();
    let s = recording(&[encoder
        .encode(&SceneFrame::Score(score.clone()))
        .unwrap()
        .to_vec()]);
    let resolved = Frame::at(&s, 0.).query().resolve();
    assert!(resolved.pieces.is_err());
    let saved = resolved.score.unwrap().value;
    let transforms = layout.fixture_transforms(&parts, Some(&saved));
    assert_eq!(transforms, layout.fixture_transforms(&parts, Some(&score)));
    let rest = layout.fixture_transforms(&parts, None);
    assert_ne!(rest[i], transforms[i]);
    let other = ozton_simulator::ScoreRecord {
        game_id: "unrelated".into(),
        ..score
    };
    assert_eq!(rest, layout.fixture_transforms(&parts, Some(&other)));
}
