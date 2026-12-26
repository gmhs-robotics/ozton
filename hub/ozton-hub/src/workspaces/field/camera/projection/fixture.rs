use std::{sync::Arc, time::Instant};

use image::{GrayImage, ImageFormat};
use serde::Deserialize;

use super::*;
use crate::{
    companion::{Frame, Pose, Projection, Sample},
    field_map::{field_map, Identity},
};

#[derive(Deserialize)]
struct SequenceFixture {
    schema_version: u32,
    field_map: Identity,
    intrinsics_px: Intrinsics,
    frames: Vec<FrameFixture>,
}

#[derive(Deserialize)]
struct Intrinsics {
    width: u32,
    height: u32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
}

#[derive(Deserialize)]
struct FrameFixture {
    frame_sequence: u64,
    image: String,
    expect_fix: bool,
    camera: CameraPose,
    gps_strips: Vec<StripReference>,
    robot_tags: Vec<RobotTagReference>,
}

#[derive(Deserialize)]
struct CameraPose {
    position_m: [f32; 3],
    forward: [f32; 3],
    up: [f32; 3],
}

#[derive(Deserialize)]
struct StripReference {
    id: u8,
    first_column: usize,
    end_column_exclusive: usize,
    corners_px: [[f32; 2]; 4],
}

#[derive(Deserialize)]
struct RobotTagReference {
    id: u16,
    corners_px: [[f32; 2]; 4],
}

impl FrameFixture {
    fn aligned_frame(&self, field_map: &Identity, i: &Intrinsics) -> AlignedFrame {
        let [x_m, y_m, height_m] = self.camera.position_m;
        let projection = Projection {
            field_map: Some(field_map.clone()),
            frame_sequence: Some(self.frame_sequence),
            image_aspect_ratio: None,
            height_m,
            forward: self.camera.forward,
            up: self.camera.up,
            fx: i.fx / i.width as f32,
            fy: i.fy / i.height as f32,
            cx: i.cx / i.width as f32,
            cy: i.cy / i.height as f32,
        };
        AlignedFrame {
            frame: Sample {
                received: Instant::now(),
                value: Arc::new(Frame {
                    sequence: self.frame_sequence,
                    width: i.width as usize,
                    height: i.height as usize,
                    rgba: Vec::new(),
                }),
            },
            pose: Pose {
                capture_time_unix_us: None,
                field_map: None,
                robot_reference: None,
                sequence: self.frame_sequence,
                x_m,
                y_m,
                heading_rad: (-self.camera.forward[0]).atan2(self.camera.forward[1]),
                projection: Some(projection.clone()),
                viewpoint: None,
            },
            projection,
        }
    }
}

fn fixture_jpeg(name: &str) -> &'static [u8] {
    match name {
        "gps-seq-01.jpg" => include_bytes!("../../../../../companion/fixtures/gps-seq-01.jpg"),
        "gps-seq-02.jpg" => include_bytes!("../../../../../companion/fixtures/gps-seq-02.jpg"),
        "gps-seq-03.jpg" => include_bytes!("../../../../../companion/fixtures/gps-seq-03.jpg"),
        "gps-seq-04.jpg" => include_bytes!("../../../../../companion/fixtures/gps-seq-04.jpg"),
        "gps-seq-05.jpg" => include_bytes!("../../../../../companion/fixtures/gps-seq-05.jpg"),
        "gps-seq-06.jpg" => include_bytes!("../../../../../companion/fixtures/gps-seq-06.jpg"),
        other => panic!("unexpected fixture image {other}"),
    }
}

#[test]
fn gps_moving_sequence_projects_all_four_walls_onto_the_jpegs() {
    let fixture: SequenceFixture = serde_json::from_str(include_str!(
        "../../../../../companion/fixtures/gps-sequence-v1.json"
    ))
    .unwrap();
    let map = field_map();
    assert_eq!(fixture.schema_version, 1);
    assert_eq!(fixture.field_map, map.identity);
    assert_eq!(fixture.frames.len(), 6);

    let gps = &map.gps;
    let column_width = 2.0 * gps.inner_wall_m / gps.columns_per_strip as f32;
    let code = gps.top_row();
    let mut covered_walls = std::collections::BTreeSet::new();
    let mut saw_loss_frame = false;
    let mut saw_reacquisition = false;
    let mut saw_robot_tag = false;

    for frame_spec in &fixture.frames {
        if !frame_spec.expect_fix {
            saw_loss_frame = true;
        } else if saw_loss_frame {
            saw_reacquisition = true;
        }
        let raster =
            image::load_from_memory_with_format(fixture_jpeg(&frame_spec.image), ImageFormat::Jpeg)
                .unwrap()
                .into_luma8();
        assert_eq!(
            raster.dimensions(),
            (fixture.intrinsics_px.width, fixture.intrinsics_px.height)
        );
        let aligned = frame_spec.aligned_frame(&fixture.field_map, &fixture.intrinsics_px);
        assert_eq!(
            Some(aligned.frame.value.sequence),
            aligned.projection.frame_sequence
        );
        let matrix = view_projection(&aligned);
        let pixel = |point: Vec3| {
            let ndc = matrix.project_point3(scene::ground(point.x, point.y, point.z));
            vec2(
                (ndc.x + 1.0) * 0.5 * raster.width() as f32,
                (1.0 - ndc.y) * 0.5 * raster.height() as f32,
            )
        };

        for reference in &frame_spec.gps_strips {
            covered_walls.insert(reference.id);
            let strip = gps
                .strips
                .iter()
                .find(|strip| strip.id == reference.id)
                .unwrap();
            let start = Vec3::from_array(strip.start_top_corner_m);
            let right = Vec3::from_array(strip.column_tangent) * column_width;
            let down = Vec3::NEG_Z * gps.row_height_m;
            let at = |column: f32, row: f32| pixel(start + right * column + down * row);
            let first = reference.first_column as f32;
            let end = reference.end_column_exclusive as f32;
            assert_corners(
                [at(first, 0.0), at(end, 0.0), at(end, 2.0), at(first, 2.0)],
                reference.corners_px,
            );
            for column in reference.first_column..reference.end_column_exclusive {
                let dark_top = code[(strip.phase + column) % code.len()];
                let center = column as f32 + 0.5;
                assert_eq!(
                    is_light(&raster, at(center, 0.5)),
                    !dark_top,
                    "seq {} strip {} top column {column}",
                    frame_spec.frame_sequence,
                    strip.id
                );
                assert_eq!(
                    is_light(&raster, at(center, 1.5)),
                    dark_top,
                    "seq {} strip {} bottom column {column}",
                    frame_spec.frame_sequence,
                    strip.id
                );
            }
        }
        for tag in &frame_spec.robot_tags {
            assert!((200..=255).contains(&tag.id));
            assert_eq!(tag.corners_px.len(), 4);
            saw_robot_tag = true;
        }
    }

    assert_eq!(covered_walls, [1, 2, 3, 4].into_iter().collect());
    assert!(saw_loss_frame);
    assert!(saw_reacquisition);
    assert!(saw_robot_tag);
}

fn assert_corners(projected: [Vec2; 4], reference: [[f32; 2]; 4]) {
    for (actual, reference) in projected.into_iter().zip(reference) {
        assert!(
            actual.abs_diff_eq(Vec2::from_array(reference), 0.01),
            "{actual:?} vs {reference:?}"
        );
    }
}

fn is_light(raster: &GrayImage, pixel: Vec2) -> bool {
    raster.get_pixel(pixel.x.floor() as u32, pixel.y.floor() as u32)[0] > 128
}
