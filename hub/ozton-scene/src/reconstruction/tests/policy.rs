use super::*;

#[test]
fn policy_resolves_only_fresh_axes_and_rebuilds_after_late_insertions() {
    use crate::resolution::{Policy, Query};
    let robot = drivetrain();
    let port = robot.motors[0].port;
    let id = robot.motors[0].joint_id.as_ref().unwrap();
    let model = Reconstruction::new(&robot).unwrap();
    let log = session([encoder(0, port, 0.), encoder(100, port, 1.)]);
    let query = Query {
        session: Some(&log),
        model: Some(&model),
        seconds: 0.05,
        ..Default::default()
    };
    assert!(
        Query {
            policy: Policy::Observed,
            ..query
        }
        .motion()
        .is_err()
    );
    let before = query.motion().unwrap();
    assert_eq!(before.evidence.records.len(), 2);
    assert_eq!(before.value.axes[id], Origin::Measured);
    let mut late = log.clone();
    let mut row = session([encoder(50, port, 3.)]).rows.remove(0);
    row.line = 3;
    row.time = Some(0.05);
    late.rows.insert(1, row);
    let updated = Query {
        session: Some(&late),
        ..query
    }
    .motion()
    .unwrap();
    assert_eq!(updated.evidence.records.len(), 1);
    assert_eq!(updated.evidence.records[0].line, 3);
    assert_eq!(query.motion().unwrap().evidence, before.evidence);
    let gap = session([
        encoder(0, port, 0.),
        record(40, "TELEMETRY_GAP", &[]),
        encoder(100, port, 4.),
    ]);
    assert!(
        Query {
            session: Some(&gap),
            ..query
        }
        .motion()
        .is_err()
    );
}

#[test]
fn observed_joints_hold_and_cad_prefers_the_joint_over_encoder_feedback() {
    use crate::{
        replay::Frame,
        resolution::{Origin as EvidenceOrigin, Policy, Query},
    };
    let robot = drivetrain();
    let m = &robot.motors[0];
    let id = m.joint_id.as_deref().unwrap();
    let log = session([joint(id, 0, 0.), encoder(0, m.port, 9.), joint(id, 100, 1.)]);
    let f = Frame::at(&log, 0.05);
    let measured = f
        .with_policy(Policy::Observed)
        .joint_samples()
        .next()
        .unwrap();
    assert_eq!(measured.value.position, 0.);
    assert_eq!(measured.evidence.origin, EvidenceOrigin::Recorded);
    assert_eq!(f.joints().next().unwrap().position, 0.5);
    let model = Reconstruction::new(&robot).unwrap();
    let sample = Query {
        model: Some(&model),
        ..f.query()
    }
    .motion()
    .unwrap();
    assert_eq!(
        sample
            .evidence
            .records
            .iter()
            .map(|r| r.line)
            .collect::<Vec<_>>(),
        [1, 3]
    );
}

fn joint(id: &str, ms: u64, position: f64) -> Vec<u8> {
    joint_from(id, ms, position, ozton_log::JointSource::Robot)
}

fn joint_from(id: &str, ms: u64, position: f64, source: ozton_log::JointSource) -> Vec<u8> {
    let mut raw = vec![];
    ozton_log::JointPosition {
        source,
        name: id,
        unit: ozton_log::JointUnit::Radians,
        position,
        velocity: Some(position * 2.),
    }
    .encode(&mut raw, Duration::from_millis(ms))
    .unwrap();
    raw
}

#[test]
fn cad_and_joint_samples_share_duplicates_cadence_gaps_and_evidence() {
    let robot = drivetrain();
    let id = &robot.joints[0].id;
    let model = Reconstruction::new(&robot).unwrap();
    let log = session([
        joint(id, 0, 0.),
        joint(id, 20, 1.),
        joint(id, 20, 2.),
        joint(id, 150, 5.),
        record(160, "TELEMETRY_GAP", &[]),
        joint(id, 170, 7.),
    ]);
    for (seconds, expected) in [
        (0.01, Some((1., vec![1, 3]))),
        (0.02, Some((2., vec![3]))),
        (0.04, Some((2., vec![3]))),
        (0.08, None),
        (0.155, Some((5., vec![4]))),
        (0.16, None),
        (0.17, Some((7., vec![6]))),
        (0.01, Some((1., vec![1, 3]))),
    ] {
        let frame = crate::replay::Frame::at(&log, seconds);
        let sample = frame.joint_samples().next();
        let motion = Query {
            model: Some(&model),
            ..frame.query()
        }
        .motion();
        if let Some((position, lines)) = expected {
            let sample = sample.unwrap();
            assert_eq!(sample.value.position, position);
            assert_eq!(sample.value.velocity, Some(2. * position));
            assert_eq!(
                sample
                    .evidence
                    .records
                    .iter()
                    .map(|record| record.line)
                    .collect::<Vec<_>>(),
                lines
            );
            let motion = motion.unwrap();
            assert_eq!(motion.evidence.records, sample.evidence.records);
            assert_eq!(motion.value.axes[id], Origin::Measured);
        } else {
            assert!(sample.is_none());
            assert!(motion.is_err());
        }
    }
}

#[test]
fn authored_occurrence_uses_fresh_robot_measurements_without_a_physical_axis() {
    use glam::Mat4;
    use ozton_analysis::project::{CadJoint, CadJointMotion};

    use crate::{articulation::Articulation, cad::Instance, replay::Frame};

    let binding = CadJoint {
        motion: CadJointMotion::Rotation,
        onshape_occurrence: vec!["arm".into()],
        gltf_node: None,
        axis_right_forward_up: [0., 0., 1.],
        origin_right_forward_up_m: [0.; 3],
        position_at_rest: 0.25,
    };
    let instance = Instance {
        mesh: 0,
        transform: Mat4::IDENTITY,
        path: vec!["arm".into(), "tip".into()],
        nodes: vec![],
        label: "Tip".into(),
        owner: "arm".into(),
        clear: false,
    };
    let (articulation, issues) =
        Articulation::bind(&BTreeMap::from([("surveyed".into(), binding)]), &[instance]);
    assert!(issues.is_empty());
    let log = session([
        joint("surveyed", 0, 0.25),
        joint("surveyed", 100, 1.25),
        record(120, "TELEMETRY_GAP", &[]),
        joint_from("surveyed", 130, 2., ozton_log::JointSource::Reference),
    ]);
    let model = Reconstruction::new(&drivetrain()).unwrap();
    let frame = Frame::at(&log, 0.05);
    assert!(
        Query {
            model: Some(&model),
            ..frame.query()
        }
        .motion()
        .is_err()
    );
    let pose = articulation.pose(frame.joints()).unwrap();
    let transform = articulation.transform_instance(0, &pose);
    assert!(transform.abs_diff_eq(Mat4::from_rotation_y(0.5), 1e-6));
    assert!(articulation.pose(Frame::at(&log, 0.13).joints()).is_none());
}

#[test]
fn reference_joint_does_not_replace_robot_evidence() {
    let robot = drivetrain();
    let id = &robot.joints[0].id;
    let model = Reconstruction::new(&robot).unwrap();
    let log = session([
        joint(id, 0, 0.),
        joint_from(id, 50, 3., ozton_log::JointSource::Reference),
        joint(id, 100, 1.),
    ]);
    let frame = crate::replay::Frame::at(&log, 0.05);
    let samples: Vec<_> = frame.joint_samples().collect();
    assert_eq!(samples.len(), 2);
    let measured = samples
        .iter()
        .find(|sample| sample.value.source == ozton_log::JointSource::Robot)
        .unwrap();
    assert_eq!(measured.value.position, 0.5);
    let motion = Query {
        model: Some(&model),
        ..frame.query()
    }
    .motion()
    .unwrap();
    assert_eq!(motion.evidence.records, measured.evidence.records);
}
