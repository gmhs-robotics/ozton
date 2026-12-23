use std::time::Duration;

use ozton_log::{self as wire, PoseMethod, RobotPose, Source};

use super::*;

fn capture(source: Source, method: PoseMethod, base: u64, last: u64) -> Session {
    let mut frames = wire::FILE_HEADER.to_vec();
    let mut packet = Vec::new();
    source.encode(&mut packet, 0).unwrap();
    frames.extend_from_slice(&packet);
    for (time, x) in [(0, 0.0), (last, 1.0)] {
        RobotPose::new(method, [x, 0.0, 0.0])
            .encode(&mut packet, Duration::from_micros(base + time), [])
            .unwrap();
        frames.extend_from_slice(&packet);
    }
    log::parse(frames.as_slice()).unwrap().pop().unwrap()
}

#[test]
fn synchronization_preserves_original_clocks_and_maps_drift() {
    let mut combined = SynchronizedSession::new();
    for (id, category, method, base, span) in [
        (
            "a",
            Source::PhysicalHardware,
            PoseMethod::Estimated,
            842_000,
            1_000_000,
        ),
        (
            "b",
            Source::ExternalObservation,
            PoseMethod::Observed,
            1_770_000_000_000_000,
            1_020_000,
        ),
    ] {
        let first = Anchor {
            elapsed_us: 0,
            session_us: -500_000,
            uncertainty_us: Some(10),
        };
        let second = Some(Anchor {
            elapsed_us: span as i64,
            session_us: 500_000,
            uncertainty_us: None,
        });
        combined
            .set_input(
                id.into(),
                id.into(),
                0,
                ClockMap { first, second },
                capture(category, method, base, span),
            )
            .unwrap();
    }
    let rows = combined.rows(499_999, 500_001);
    assert_eq!(rows.len(), 2);
    assert!(rows.iter().all(|row| row.session_us == 500_000));
    assert_eq!(rows[0].row.timestamp_us, Some(1_842_000));
    assert_eq!(rows[1].row.timestamp_us, Some(1_770_000_001_020_000));
    assert_eq!(
        combined.sources().next().unwrap().1.stream_sources[&0],
        Some(Source::PhysicalHardware)
    );

    let (left, left_clock) = combined.pose("a", "robot").unwrap();
    let (right, right_clock) = combined.pose("b", "camera").unwrap();
    let report = crate::pose_comparison::compare(
        left,
        right,
        crate::pose_comparison::Alignment::Synchronized {
            left: left_clock,
            right: right_clock,
        },
        0.01,
    )
    .unwrap();
    assert_eq!(report["coverage"]["exact"], 2);
    assert_eq!(report["residuals"]["translation_m"]["rms"], 0.0);
    assert_eq!(report["left"]["last_aligned_s"], 0.5);
    assert_eq!(report["right"]["last_aligned_s"], 0.5);
}
