//! Chassis-mounted prints are display geometry only. No physics or mass properties.
use glam::Vec3;
use ozton_analysis::project::RobotTag;
use ozton_scene::field_map::{field_map, ROBOT_TAG_CODES};

use crate::models::{
    gpu::{GpuMesh, GpuVertex},
    RobotModel,
};

// Nominal sheet caliper for rendering. The mount is the support surface.
const PAPER_M: f32 = 0.0001;

impl RobotModel {
    pub(crate) fn mount_tags(&mut self, mounts: &[RobotTag]) {
        self.paper = prints(mounts);
    }
}

fn prints(mounts: &[RobotTag]) -> Option<GpuMesh> {
    let family = &field_map().apriltag;
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let mut quad = |points: [Vec3; 4], normal: Vec3, ink: bool| {
        let base = vertices.len() as u32;
        let v = if ink { 0.01 } else { 0.96 };
        vertices.extend(
            points
                .map(|p| GpuVertex::lit(p.to_array(), normal.to_array(), [v, v, v, 1.], 0., 0.95)),
        );
        indices.extend([0, 1, 2, 0, 2, 3].map(|i| base + i));
    };
    for tag in mounts.iter().filter(|t| t.validate().is_ok()) {
        let code = ROBOT_TAG_CODES[(tag.id - u32::from(family.robot_id_range[0])) as usize];
        let to_view = |[x, y, z]: [f64; 3]| Vec3::new(x as f32, z as f32, -(y as f32));
        let center = to_view([tag.right_m, tag.forward_m, tag.height_m]);
        let (r, t) = tag.axes();
        let right = to_view(r);
        let top = to_view(t);
        let normal = right.cross(top);
        let pitch = tag.size_m as f32 / f32::from(family.width_at_border);
        let width = family.total_width;
        let margin = (width - family.width_at_border) / 2;
        let corner = |x, y| {
            let d = |c| (f32::from(c) - f32::from(width) * 0.5) * pitch;
            center + right * d(x) - top * d(y) + normal * PAPER_M
        };
        // Each cell owns its whole face, so ink never fights a coplanar white quad.
        for y in 0..width {
            for x in 0..width {
                let inside =
                    (margin..width - margin).contains(&x) && (margin..width - margin).contains(&y);
                let ink = inside
                    && !family.bit_cells.iter().enumerate().any(|(i, &cell)| {
                        cell == [x - margin, y - margin]
                            && (code >> (family.bit_cells.len() - 1 - i)) & 1 != 0
                    });
                quad(
                    [
                        corner(x, y),
                        corner(x, y + 1),
                        corner(x + 1, y + 1),
                        corner(x + 1, y),
                    ],
                    normal,
                    ink,
                );
            }
        }
        let face = [
            corner(0, 0),
            corner(0, width),
            corner(width, width),
            corner(width, 0),
        ];
        let back = face.map(|p| p - normal * PAPER_M);
        quad([back[3], back[2], back[1], back[0]], -normal, false);
        for (i, side) in [-right, -top, right, top].into_iter().enumerate() {
            let j = (i + 1) % 4;
            quad([face[i], back[i], back[j], face[j]], side, false);
        }
    }
    (!vertices.is_empty()).then(|| GpuMesh::from_indexed(vertices, indices))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn printed_square_has_a_white_back_quiet_zone_and_oriented_ink() {
        let mut tag = super::super::at_point(Vec3::Y, 0.08, &[]).unwrap();
        for side in [false, true] {
            tag.side_mount = side;
            let sheet = prints(&[tag]).unwrap();
            let data = sheet.data();
            let normal = if side { Vec3::Z } else { Vec3::Y };
            let front = &data.vertices[..400];
            assert!(front
                .iter()
                .all(|v| ((Vec3::from(v.pos) - Vec3::Y).dot(normal) - PAPER_M).abs() < 1e-6));
            assert!((data.bounds.1.x - data.bounds.0.x - 0.1).abs() < 1e-6);
            assert_eq!(front[0].color[0], 0.96);
            assert_eq!(front[44].color[0], 0.01);
            assert_eq!(
                front
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .filter(|v| v[0].color[0] < 0.5)
                    .count(),
                64 - ROBOT_TAG_CODES[0].count_ones() as usize
            );
            assert!(data.vertices[400..].iter().all(|v| v.color[0] > 0.9));
        }
    }
}
