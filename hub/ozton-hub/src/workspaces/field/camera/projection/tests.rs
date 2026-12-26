use std::time::Instant;

use super::*;

fn aligned_fixture() -> AlignedFrame {
    let pose: Pose =
        serde_json::from_str(include_str!("../../../../../companion/v1/projection.json")).unwrap();
    AlignedFrame {
        frame: Sample {
            received: Instant::now(),
            value: Arc::new(Frame {
                sequence: 1,
                width: 160,
                height: 120,
                rgba: Vec::new(),
            }),
        },
        pose: pose.clone(),
        projection: pose.projection.unwrap(),
    }
}

#[test]
fn optics_respect_field_axes_roll_and_off_center_intrinsics() {
    let mut frame = aligned_fixture();
    frame.projection.forward = [-1.0, 0.0, 0.0];
    frame.projection.up = [0.0, 1.0, 0.0];
    let matrix = view_projection(&frame);
    let pixel = |point| {
        let ndc = matrix.project_point3(point);
        vec2((ndc.x + 1.0) * 0.5, (1.0 - ndc.y) * 0.5)
    };
    let subject = scene::ground(
        frame.pose.x_m - 2.0,
        frame.pose.y_m,
        frame.projection.height_m,
    );
    let p = &frame.projection;
    assert!(pixel(subject).abs_diff_eq(vec2(p.cx, p.cy), 1e-6));
    let above = subject + scene::ground(0.0, 0.2, 0.0);
    assert!(pixel(above).abs_diff_eq(vec2(p.cx, p.cy - p.fy * 0.1), 1e-6));
    let right = subject + scene::ground(0.0, 0.0, -0.2);
    assert!(pixel(right).abs_diff_eq(vec2(p.cx + p.fx * 0.1, p.cy), 1e-6));
}

#[test]
fn projected_gps_landmarks_follow_the_wire_camera_model() {
    let frame = aligned_fixture();
    let map = crate::field_map::field_map();
    assert_eq!(frame.projection.field_map.as_ref(), Some(&map.identity));
    let matrix = view_projection(&frame);
    let pixel = |[x, y, z]: [f32; 3]| {
        let ndc = matrix.project_point3(scene::ground(x, y, z));
        vec2((ndc.x + 1.0) * 0.5, (1.0 - ndc.y) * 0.5)
    };
    // Independent pinhole projection for the stock GPS strip midpoint in the wire fixture.
    let strip = &map.gps.strips[3];
    let meters = 63.0 * 2.0 * map.gps.inner_wall_m / map.gps.columns_per_strip as f32;
    let midpoint = std::array::from_fn(|axis| {
        strip.start_top_corner_m[axis] + meters * strip.column_tangent[axis]
    });
    assert!(pixel(midpoint).abs_diff_eq(vec2(0.4879168, 0.2129114), 1e-6));
}

#[test]
fn pose_only_view_follows_the_latest_exposure_and_falls_back_when_stale() {
    let paired = aligned_fixture();
    let mut camera = Phone::default();
    camera.frame = Some(paired.frame.clone());
    camera.alignment = Some(Arc::new(Sample {
        received: Instant::now(),
        value: aligned_fixture(),
    }));
    let (_, frame) = live_view(&camera);
    assert!(frame.is_some());

    let mut pose = paired.pose;
    let mut viewpoint = pose.projection.take().unwrap();
    viewpoint.frame_sequence = None;
    viewpoint.image_aspect_ratio = Some(9.0 / 16.0);
    pose.x_m += 0.3;
    let expected = OpticalCamera::new(&pose, &viewpoint, 9.0 / 16.0);
    pose.viewpoint = Some(viewpoint);
    camera.pose = Some(Sample {
        received: Instant::now(),
        value: pose,
    });
    let (optical, frame) = live_view(&camera);
    assert!(frame.is_none());
    let optical = optical.unwrap();
    assert_eq!(optical.position(), expected.position());
    assert_eq!(optical.matrix(), expected.matrix());
    assert_eq!(optical.aspect(), 9.0 / 16.0);

    camera.frame = None;
    camera.alignment = None;
    assert!(live_view(&camera).0.is_some());
    camera.pose.as_mut().unwrap().received = Instant::now() - STALE_AFTER;
    assert!(live_view(&camera).0.is_none());
}

#[test]
fn unmatched_jpeg_frames_clear_alignment_until_reacquisition() {
    let paired = aligned_fixture();
    let mut camera = Phone::default();
    camera.frame = Some(paired.frame.clone());
    camera.alignment = Some(Arc::new(Sample {
        received: Instant::now(),
        value: paired,
    }));
    for sequence in [1, 2, 3] {
        let frame = camera.frame.as_mut().unwrap();
        Arc::make_mut(&mut frame.value).sequence = sequence;
        assert_eq!(live_view(&camera).0.is_some(), sequence <= 2);
    }
    let mut paired = aligned_fixture();
    paired.frame = camera.frame.clone().unwrap();
    paired.projection.frame_sequence = Some(3);
    camera.alignment = Some(Arc::new(Sample {
        received: Instant::now(),
        value: paired,
    }));
    assert!(live_view(&camera).0.is_some());
}
