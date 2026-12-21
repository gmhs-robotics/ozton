use std::time::Duration;

use ozton_diagnostics::{serial::Frame, wire};

use super::*;

fn trace() -> ReferenceTrace {
    let initial: RobotReference = serde_json::from_str(include_str!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/companion/v1/robot-reference.json"
    )))
    .unwrap();
    let mut trace = ReferenceTrace::default();
    trace.origin_us = initial.capture_unix_us;
    for elapsed_us in [0, 200_000, 400_000, 1_000_000, 1_200_000, 1_400_000] {
        let mut reference = initial.clone();
        reference.capture_unix_us += elapsed_us;
        reference.heading_rad = -3.10;
        trace.samples.push_back(reference);
    }
    trace
}

fn recording(mode: &str, enabled: bool, include_mode: bool) -> Session {
    // Encode the same timestamped diagnostic rows as the SD card producer.
    let mut bytes = wire::FILE_HEADER.to_vec();
    for (index, time_ms) in [1000, 2000, 3000].into_iter().enumerate() {
        let frame = Frame {
            sequence: index as u64 + 1,
            time: Duration::from_millis(time_ms),
        };
        if include_mode || index != 1 {
            frame
                .write_row(
                    &mut bytes,
                    "LOCALIZATION",
                    format_args!("estimator={mode},corrections_enabled={enabled}"),
                )
                .unwrap();
        }
        frame
            .write_row(
                &mut bytes,
                "ROBOT_POSE",
                format_args!("source=robot,x_m=0.12,y_m=-0.11,heading_rad=3.10"),
            )
            .unwrap();
    }
    ozton_analysis::log::parse(bytes.as_slice())
        .unwrap()
        .pop()
        .unwrap()
}

#[test]
fn camera_and_sd_clocks_use_two_shared_events_and_compare_signed_pose_deltas() {
    let trace = trace();
    let log = recording("MCL", true, true);
    let start = Event {
        camera: 0.2,
        log: 0.0,
    };
    let end = Event {
        camera: 1.4,
        log: 1.5,
    };
    let alignment = Alignment::new(start, end).unwrap();
    assert!((alignment.scale() - 0.8).abs() < 1e-12);
    let (delta, sample, offset) = comparison(&trace, &alignment, &log, 1.0).unwrap();
    assert!((delta[0] - 0.30).abs() < 1e-6);
    assert!((delta[1] + 0.20).abs() < 1e-6);
    assert!((delta[2] - (std::f64::consts::TAU - 6.2)).abs() < 1e-6);
    assert!((trace.elapsed(sample) - 1.0).abs() < 1e-12);
    assert!(offset.abs() < 1e-12);
    assert!(alignment.camera_time(-0.01).is_none());
    assert!(alignment.camera_time(1.51).is_none());
    assert!(Alignment::new(end, start).is_none());
    assert!(Alignment::new(start, start).is_none());
    assert!(comparison(&trace, &alignment, &log, 1.2).is_none());
    assert!(comparison(&trace, &alignment, &recording("Odometry", true, true), 1.0).is_none());
    assert!(comparison(&trace, &alignment, &recording("MCL", false, true), 1.0).is_none());
    assert!(comparison(&trace, &alignment, &recording("MCL", true, false), 1.0).is_none());
}

#[test]
fn camera_coverage_excludes_drops_and_never_extrapolates() {
    let trace = trace();
    let alignment = Alignment::new(
        Event {
            camera: 0.0,
            log: 1.0,
        },
        Event {
            camera: 1.4,
            log: 2.4,
        },
    )
    .unwrap();
    assert!((coverage(&trace, &alignment) - 1.1 / 1.4).abs() < 1e-12);
    assert!(nearest(&trace, 0.7).is_none());
    assert!(nearest(&trace, -0.01).is_none());
    assert!(nearest(&trace, 1.41).is_none());
    assert_eq!(trace.elapsed(nearest(&trace, 1.08).unwrap()), 1.0);
}
