//! CPU cost of preparing a complete replay trail, excluding file loading and GPU work.
use std::time::{Duration, Instant};

use ozton_log as wire;

use super::{Color, Trail};
use crate::render3d::{self, Camera3D};

#[test]
#[ignore = "run in release with --ignored --nocapture"]
fn replay_trail_cost() {
    let frames = std::env::var("TRAIL_FRAMES")
        .map(|v| v.parse::<usize>().unwrap())
        .unwrap_or(100);
    assert!(frames > 0);
    for count in [600, 6_000, 60_000] {
        let mut recording = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        let x = |i: usize| (i % 100) as f64 * 0.02;
        for i in 0..count {
            wire::RobotPose::new(wire::PoseMethod::Truth, [x(i), 0., 0.])
                .encode(&mut frame, Duration::from_millis(i as u64 * 10), [])
                .unwrap();
            recording.extend_from_slice(&frame);
        }
        let sessions = crate::log::parse(recording.as_slice()).unwrap();
        let mut samples = Vec::with_capacity(frames);
        for n in 0..=frames {
            render3d::set_camera(&Camera3D::default(), Default::default());
            let cursor = count / 2 + n % (count / 2);
            let start = Instant::now();
            Trail::new(cursor as f64 * 0.01, true, true)
                .draw_simulation(&sessions[0], Color::new(1., 1., 1., 1.));
            let lines = render3d::take_scene_pass().unwrap().lines;
            let elapsed = start.elapsed();
            assert_eq!(lines.len(), count - 1);
            for (i, line) in lines.iter().enumerate() {
                assert_eq!(line.a[0], x(i) as f32);
                assert_eq!(line.b[0], x(i + 1) as f32);
            }
            if n > 0 {
                samples.push(elapsed);
            }
        }
        samples.sort_unstable();
        let percentile = |p: usize| samples[(frames * p).div_ceil(100) - 1];
        let over = samples
            .iter()
            .filter(|s| s.as_secs_f64() > 1. / 120.)
            .count();
        println!(
            "{count} poses, {frames} frames, p50 {:?}, p95 {:?}, p99 {:?}, max {:?}, over 8.33 ms {over}",
            percentile(50),
            percentile(95),
            percentile(99),
            percentile(100)
        );
    }
}
