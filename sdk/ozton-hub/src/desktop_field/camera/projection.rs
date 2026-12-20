//! Off-axis perspective matching the intrinsics of an upright JPEG.
use egui_macroquad::egui as eg;
use macroquad::prelude::*;

use crate::{companion::AlignedFrame, scene};

#[cfg(test)]
mod fixture;

pub(super) struct OpticalCamera {
    matrix: Mat4,
    viewport: (i32, i32, i32, i32),
}

impl OpticalCamera {
    pub fn eye(frame: &AlignedFrame) -> Vec3 {
        scene::ground(frame.pose.x_m, frame.pose.y_m, frame.projection.height_m)
    }

    pub fn forward(frame: &AlignedFrame) -> Vec3 {
        let [x, y, z] = frame.projection.forward;
        scene::ground(x, y, z).normalize()
    }

    pub fn new(rect: eg::Rect, frame: &AlignedFrame) -> Self {
        Self {
            matrix: view_projection(frame),
            viewport: scene::viewport(rect),
        }
    }
}

fn view_projection(frame: &AlignedFrame) -> Mat4 {
    let p = &frame.projection;
    let [x, y, z] = p.up;
    let view = Mat4::look_to_rh(
        OpticalCamera::eye(frame),
        OpticalCamera::forward(frame),
        scene::ground(x, y, z).normalize(),
    );
    let (near, far) = (0.02, 35.0);
    // Image coordinates start at the top left. GL NDC is centered and Y points up.
    let projection = Mat4::from_cols(
        vec4(2.0 * p.fx, 0.0, 0.0, 0.0),
        vec4(0.0, 2.0 * p.fy, 0.0, 0.0),
        vec4(
            1.0 - 2.0 * p.cx,
            2.0 * p.cy - 1.0,
            -(far + near) / (far - near),
            -1.0,
        ),
        vec4(0.0, 0.0, -2.0 * near * far / (far - near), 0.0),
    );
    projection * view
}

impl Camera for OpticalCamera {
    fn matrix(&self) -> Mat4 {
        self.matrix
    }

    fn depth_enabled(&self) -> bool {
        true
    }

    fn render_pass(&self) -> Option<RenderPass> {
        None
    }

    fn viewport(&self) -> Option<(i32, i32, i32, i32)> {
        Some(self.viewport)
    }
}

#[cfg(test)]
fn aligned_fixture() -> AlignedFrame {
    use std::{sync::Arc, time::Instant};

    use crate::companion::{Frame, Pose, Sample};

    let pose: Pose =
        serde_json::from_str(include_str!("../../../companion/v1/projection.json")).unwrap();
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
fn projected_practice_landmarks_follow_the_wire_camera_model() {
    let frame = aligned_fixture();
    let map = crate::field_map::practice_map();
    assert_eq!(frame.projection.field_map.as_ref(), Some(&map.identity));
    let matrix = view_projection(&frame);
    let pixel = |[x, y, z]: [f32; 3]| {
        let ndc = matrix.project_point3(scene::ground(x, y, z));
        vec2((ndc.x + 1.0) * 0.5, (1.0 - ndc.y) * 0.5)
    };
    // Independent pinhole projections for the pose in the wire fixture.
    let tag = map.apriltag.tags.iter().find(|tag| tag.id == 106).unwrap();
    assert!(pixel(tag.corners_m[0]).abs_diff_eq(vec2(0.34687266, 0.23175646), 1e-6));
    assert!(pixel(tag.corners_m[1]).abs_diff_eq(vec2(0.36921707, 0.23175646), 1e-6));
    assert!(pixel(tag.corners_m[2]).abs_diff_eq(vec2(0.37142497, 0.2602411), 1e-6));
    let strip = &map.gps.strips[3];
    let meters = 63.0 * 2.0 * map.gps.inner_wall_m / map.gps.columns_per_strip as f32;
    let midpoint = std::array::from_fn(|axis| {
        strip.start_top_corner_m[axis] + meters * strip.column_tangent[axis]
    });
    assert!(pixel(midpoint).abs_diff_eq(vec2(0.4879168, 0.2129114), 1e-6));
}
