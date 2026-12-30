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
    let joint = |ms, position| {
        let mut raw = vec![];
        ozton_log::JointPosition {
            source: ozton_log::JointSource::Robot,
            name: id,
            unit: ozton_log::JointUnit::Radians,
            position,
            velocity: None,
        }
        .encode(&mut raw, Duration::from_millis(ms))
        .unwrap();
        raw
    };
    let log = session([joint(0, 0.), encoder(0, m.port, 9.), joint(100, 1.)]);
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
