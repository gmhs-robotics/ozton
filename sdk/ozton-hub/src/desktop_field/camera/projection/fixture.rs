use std::{sync::Arc, time::Instant};

use image::{GrayImage, ImageFormat};
use serde::Deserialize;

use super::*;
use crate::{
    companion::{Frame, Pose, Projection, Sample},
    field_map::{Identity, practice_map},
};

#[derive(Deserialize)]
struct Fixture {
    schema_version: u32,
    field_map: Identity,
    frame_sequence: u64,
    intrinsics_px: Intrinsics,
    camera: CameraPose,
    apriltags: Vec<TagReference>,
    partially_visible_apriltag_ids: Vec<u16>,
    gps_strips: Vec<StripReference>,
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
struct CameraPose {
    position_m: [f32; 3],
    forward: [f32; 3],
    up: [f32; 3],
}

#[derive(Deserialize)]
struct TagReference {
    id: u16,
    corners_px: [[f32; 2]; 4],
}

#[derive(Deserialize)]
struct StripReference {
    id: u8,
    first_column: usize,
    end_column_exclusive: usize,
    corners_px: [[f32; 2]; 4],
}

impl Fixture {
    fn aligned_frame(&self) -> AlignedFrame {
        let i = &self.intrinsics_px;
        let [x_m, y_m, height_m] = self.camera.position_m;
        let projection = Projection {
            field_map: Some(self.field_map.clone()),
            frame_sequence: self.frame_sequence,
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
                sequence: self.frame_sequence,
                x_m,
                y_m,
                heading_rad: (-self.camera.forward[0]).atan2(self.camera.forward[1]),
                projection: Some(projection.clone()),
            },
            projection,
        }
    }
}

#[test]
fn mixed_optical_fixture_projects_map_landmarks_onto_the_jpeg() {
    let fixture: Fixture = serde_json::from_str(include_str!(
        "../../../../companion/fixtures/optical-mixed-v1.json"
    ))
    .unwrap();
    let raster = image::load_from_memory_with_format(
        include_bytes!("../../../../companion/fixtures/optical-mixed-v1.jpg"),
        ImageFormat::Jpeg,
    )
    .unwrap()
    .into_luma8();
    let map = practice_map();
    assert_eq!(fixture.schema_version, 1);
    assert_eq!(fixture.field_map, map.identity);
    let frame = fixture.aligned_frame();
    assert_eq!(frame.frame.value.sequence, frame.projection.frame_sequence);
    assert_eq!(
        raster.dimensions(),
        (fixture.intrinsics_px.width, fixture.intrinsics_px.height)
    );
    let matrix = view_projection(&frame);
    let pixel = |point: Vec3| {
        let ndc = matrix.project_point3(scene::ground(point.x, point.y, point.z));
        vec2(
            (ndc.x + 1.0) * 0.5 * raster.width() as f32,
            (1.0 - ndc.y) * 0.5 * raster.height() as f32,
        )
    };

    let family = &map.apriltag;
    let margin = f32::from(family.quiet_zone_cells());
    let width = f32::from(family.width_at_border);
    for reference in &fixture.apriltags {
        let tag = family
            .tags
            .iter()
            .find(|tag| tag.id == reference.id)
            .unwrap();
        let corners = tag.corners_m.map(Vec3::from_array);
        assert_corners(corners.map(pixel), reference.corners_px);
        let [top_left, top_right, _, bottom_left] = corners;
        let across = (top_right - top_left) / width;
        let down = (bottom_left - top_left) / width;
        let white_cells: Vec<_> = family.white_cells(tag).collect();
        for row in 0..family.total_width {
            for col in 0..family.total_width {
                let x = f32::from(col) - margin;
                let y = f32::from(row) - margin;
                let inside = (0.0..width).contains(&x) && (0.0..width).contains(&y);
                let white = !inside || white_cells.contains(&[x as u8, y as u8]);
                let center = pixel(top_left + across * (x + 0.5) + down * (y + 0.5));
                assert_eq!(
                    is_light(&raster, center),
                    white,
                    "tag {} cell {col},{row}",
                    tag.id
                );
            }
        }
    }
    for id in fixture.partially_visible_apriltag_ids {
        let tag = family.tags.iter().find(|tag| tag.id == id).unwrap();
        let visible = tag.corners_m.into_iter().filter(|corner| {
            let p = pixel(Vec3::from_array(*corner));
            (0.0..raster.width() as f32).contains(&p.x)
                && (0.0..raster.height() as f32).contains(&p.y)
        });
        assert!((1..4).contains(&visible.count()), "partial tag {id}");
    }
    let gps = &map.gps;
    let column_width = 2.0 * gps.inner_wall_m / gps.columns_per_strip as f32;
    let code = gps.top_row();
    for reference in fixture.gps_strips {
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
                "strip {} top column {column}",
                strip.id
            );
            assert_eq!(
                is_light(&raster, at(center, 1.5)),
                dark_top,
                "strip {} bottom column {column}",
                strip.id
            );
        }
    }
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
