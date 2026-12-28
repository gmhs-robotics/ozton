use std::time::Duration;

use ozton_log::{Decoder, Value};

use super::{mcl, Arc, Cloud, Particle, Row, Session};

fn packet(kind: &str, ms: u64, version: u64) -> Row {
    let mut bytes = Vec::new();
    assert!(mcl::encode(
        &mut bytes,
        [0.75, 0.25].into_iter().map(|weight| Particle {
            x_m: weight,
            y_m: -0.5,
            heading_rad: 0.0,
            weight,
        })
    ));
    let mut frame = Vec::new();
    ozton_log::encode(
        &mut frame,
        kind,
        Some(Duration::from_millis(ms)),
        [
            ("particles", Value::Bytes(&bytes)),
            ("version", Value::Unsigned(version)),
            ("status", Value::Text("accepted")),
        ],
    )
    .unwrap();
    let mut decoder = Decoder::default();
    decoder.push(&frame);
    Row::from_packet(&decoder.next().unwrap(), ms as usize)
}

#[test]
fn particles_need_no_pose_and_preserve_recorded_weights() {
    let session = Session::from_rows(vec![packet(mcl::KIND, 150, mcl::VERSION)], 0);
    let cloud = Cloud::sample(&session, 0., None).unwrap();
    assert_eq!(cloud.points.len(), 2);
    assert_eq!(cloud.points[0].weight, 0.25);
    assert_eq!(cloud.peak, 0.75);
    assert!((cloud.effective - 1.6).abs() < 1e-5);
    assert!(Arc::ptr_eq(
        &cloud,
        &Cloud::sample(&session, 0.2, Some(&cloud)).unwrap()
    ));
    assert!(Cloud::sample(&session, 0.51, Some(&cloud)).is_none());
}

#[test]
fn scrubbing_honors_reset_time_and_future_versions() {
    let session = Session::from_rows(
        vec![
            packet("BUILD", 0, 1),
            packet(mcl::KIND, 100, mcl::VERSION),
            packet("LOCALIZATION_REGISTER", 200, 1),
            packet(mcl::KIND, 300, mcl::VERSION),
            packet(mcl::KIND, 400, mcl::VERSION + 1),
        ],
        0,
    );
    for (t, present) in [
        (0., false),
        (0.15, true),
        (0.25, false),
        (0.35, true),
        (0.45, false),
        (0.1, true),
    ] {
        assert_eq!(Cloud::sample(&session, t, None).is_some(), present);
    }
}
