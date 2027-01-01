use std::time::Duration;

use ozton_analysis::log::Row;
use ozton_log::{PoseMethod, RobotPose, Value};

use super::*;
mod simulation_parity {
    use super::*;

    #[test]
    fn live_and_replay_agree_on_pose_motion_and_piece_slots() {
        use ozton_simulator::{
            WirePiece,
            protocol::{LiveScene, TruthSnapshot},
        };
        use simulation::{SceneEncoder, SceneFrame};
        let truth = TruthSnapshot {
            x_m: 0.3,
            y_m: -0.8,
            z_m: 0.11,
            heading_rad: 1.5,
            pitch_rad: 0.2,
            roll_rad: -0.1,
            ..Default::default()
        };
        let pieces = [
            WirePiece::default(),
            WirePiece {
                active: true,
                x_m: 1.,
                quat_mq: [0., 0., 0., 1.],
                ..Default::default()
            },
        ];
        let live = LiveScene::decode(&LiveScene::encode(truth, &pieces, &BTreeMap::new()).unwrap())
            .unwrap();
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
        assert!(latest.supplies_pieces);
        assert!(replay.supplies_pieces);
        let before_track = Frame::at(&s, -1.).query().resolve();
        assert!(before_track.supplies_pieces);
        assert!(before_track.pieces.is_err());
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
        assert!(!resolved.supplies_pieces);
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
}

fn recording(rows: &[Vec<u8>]) -> Session {
    let mut decoder = ozton_log::Decoder::default();
    for row in rows {
        decoder.push(row);
    }
    Session::from_rows(
        decoder
            .enumerate()
            .map(|(i, p)| Row::from_packet(&p, i + 1))
            .collect(),
        0,
    )
}

fn pose(ms: u64, method: PoseMethod, x: f64, context: &[(&str, Value<'_>)]) -> Vec<u8> {
    let mut bytes = vec![];
    RobotPose::new(method, [x, 0., 0.])
        .encode(
            &mut bytes,
            Duration::from_millis(ms),
            context.iter().copied(),
        )
        .unwrap();
    bytes
}

#[test]
fn relative_motion_uses_the_chassis_at_the_body_timestamp() {
    let mut bodies = vec![];
    ozton_log::observation::encode_in(0, &mut bodies, simulation::BODY_POSES, 0, b"{}").unwrap();
    let s = recording(&[
        pose(0, PoseMethod::Truth, 1., &[]),
        bodies,
        pose(100, PoseMethod::Truth, 2., &[]),
    ]);
    let cursor = Frame::at(&s, 0.05);
    assert_eq!(cursor.truth().unwrap().pose.x, 1.5);
    assert_eq!(cursor.robot_relative().unwrap().0.x, 1.);
    assert!(cursor.pieces().is_none());
}

use crate::resolution::{
    Cache, Missing, Origin, Policy, PredictionBounds, Primary, Query, Revisions,
};

fn register(ms: u64) -> Vec<u8> {
    let mut bytes = Vec::new();
    ozton_log::encode(
        &mut bytes,
        "LOCALIZATION_REGISTER",
        Some(Duration::from_millis(ms)),
        [
            ("start_x_m", Value::Number(3.)),
            ("start_y_m", Value::Number(0.)),
            ("start_heading_rad", Value::Number(0.)),
        ],
    )
    .unwrap();
    bytes
}

#[test]
fn firmware_retains_its_label_and_does_not_cross_registration() {
    let s = recording(&[
        register(0),
        pose(10, PoseMethod::Estimated, 1., &[]),
        pose(110, PoseMethod::Estimated, 2., &[]),
        register(140),
        pose(150, PoseMethod::Estimated, 9., &[]),
    ]);
    let q = Frame::at(&s, 0.06).query();
    let mut cache = Cache::default();
    let a = cache.resolve(q).primary.as_ref().unwrap();
    assert_eq!(a.value.x, 1.5);
    assert_eq!(a.evidence.origin, Origin::Interpolated);
    assert_eq!(a.evidence.channel, "ROBOT_POSE [source=robot]");
    assert_eq!(a.evidence.records.len(), 3);
    let b = cache
        .resolve(Query {
            policy: Policy::Observed,
            ..q
        })
        .primary
        .as_ref()
        .unwrap();
    assert_eq!(b.value.x, 1.);
    assert_eq!(b.evidence.origin, Origin::Recorded);
    assert!((b.evidence.age_s - 0.05).abs() < 1e-12);
    let at = |seconds| Query { seconds, ..q }.resolve();
    assert_eq!(at(0.13).primary.unwrap().value.x, 2.);
    assert_eq!(at(0.14).primary.unwrap_err(), Missing::Discontinuity);
    assert_eq!(at(0.14).reference.unwrap().value.x, 3.);
    assert_eq!(at(0.15).primary.unwrap().value.x, 9.);
    assert_eq!(at(0.06).primary.unwrap().value.x, 1.5);
}

#[test]
fn camera_locks_field_identity_and_cad_are_independent() {
    let map = &crate::field_map::field_map().identity;
    let camera = |ms, x, lock, revision| {
        pose(
            ms,
            PoseMethod::Observed,
            x,
            &[
                ("field_map_id", Value::Text(&map.id)),
                ("field_map_revision", Value::Unsigned(revision)),
                ("lock_id", Value::Text(lock)),
            ],
        )
    };
    let rev = u64::from(map.revision);
    let s = recording(&[
        camera(0, 0., "a", rev),
        camera(50, 1., "b", rev),
        camera(100, 2., "b", rev + 1),
    ]);
    let q = Query {
        entity: 17,
        primary: Primary::Camera,
        revisions: Revisions {
            recorded_model: Some(8),
            model: Some(9),
            ..Default::default()
        },
        ..Frame::at(&s, 0.025).query()
    };
    let scene = q.resolve();
    assert_eq!(scene.entity, 17);
    assert_eq!(scene.primary.unwrap().value.x, 0.);
    assert!(matches!(scene.motion, Err(Missing::IncompatibleModel)));
    assert_eq!(
        Query { seconds: 0.1, ..q }.estimate().unwrap_err(),
        Missing::IncompatibleField
    );
    assert!(matches!(
        Query { seconds: 1., ..q }.estimate(),
        Err(Missing::Stale { .. })
    ));
}

#[test]
fn prediction_requires_a_validated_horizon_and_reports_error_growth() {
    let observed = |ms, x| {
        let mut p = RobotPose::new(PoseMethod::Fused, [x, 0., 0.]);
        p.uncertainty = ozton_log::PoseUncertainty {
            x_std_m: Some(0.01),
            y_std_m: Some(0.01),
            heading_std_rad: Some(0.02),
        };
        let mut bytes = vec![];
        p.encode(&mut bytes, Duration::from_millis(ms), []).unwrap();
        bytes
    };
    let s = recording(&[observed(0, 0.), observed(100, 1.)]);
    let q = Frame::at(&s, 0.125).with_policy(Policy::Predicted).query();
    assert_eq!(
        q.resolve().prediction.unwrap_err(),
        Missing::NoPredictionBounds
    );
    let q = Query {
        bounds: Some(PredictionBounds {
            horizon_s: 0.05,
            error_rates: [0.1; 3],
        }),
        ..q
    };
    let p = q.resolve().primary.unwrap();
    assert_eq!(p.evidence.origin, Origin::Predicted);
    assert_eq!(p.value.x, 1.25);
    assert!((p.evidence.uncertainty.x_std_m.unwrap() - 0.0175).abs() < 1e-9);
    assert_eq!(
        Query { seconds: 0.16, ..q }
            .resolve()
            .prediction
            .unwrap_err(),
        Missing::OutsideHorizon
    );
}
