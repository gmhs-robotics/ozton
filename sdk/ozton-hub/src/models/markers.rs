//! Optical references mounted on the native CAD geometry.

use macroquad::prelude::*;

use super::{Model, rgb};

/// Black cells, left to right, in the five Override tagCircle21h7 targets.
/// The full 9-cell grid includes the reversed border used by this family.
const APRIL_TAGS: [[u16; 9]; 5] = [
    [471, 511, 387, 395, 131, 170, 387, 511, 511],
    [479, 511, 387, 410, 155, 186, 387, 511, 463],
    [503, 511, 387, 162, 427, 386, 387, 511, 487],
    [511, 511, 387, 154, 442, 434, 387, 511, 471],
    [463, 511, 387, 170, 419, 155, 387, 511, 463],
];

const INK_OFFSET: f32 = 0.00035;
const DARK: u32 = 0x141719;
const LIGHT: u32 = 0xeceef0;

pub(super) fn goal_tags(model: &Model, root: &str, origin: Vec3, id: usize) -> Option<Mesh> {
    let parts = model.parts.get(root)?;
    let dark_positions = parts
        .iter()
        .filter(|part| part.material == "tagDark")
        .flat_map(|part| part.mesh.vertices.iter().map(|vertex| vertex.position));
    let mut mesh = MarkerMesh::default();
    let tilt = 5.0_f32.to_radians();
    for outward in [Vec3::X, Vec3::Z, Vec3::NEG_X, Vec3::NEG_Z] {
        let normal = outward * tilt.cos() + Vec3::Y * tilt.sin();
        let right = Vec3::Y.cross(normal).normalize();
        let up = normal.cross(right);
        let face = dark_positions.clone().filter(|p| p.dot(outward) > 0.0);
        let plane = face.clone().map(|p| p.dot(normal)).reduce(f32::max)?;
        let front = face.filter(|p| p.dot(normal) > plane - 0.0001);
        let (left, right_edge) = bounds(front.clone().map(|p| p.dot(right)))?;
        let (bottom, top) = bounds(front.map(|p| p.dot(up)))?;
        // The CAD's original ink reaches all four edges of the tag grid.
        let cell = ((right_edge - left) + (top - bottom)) / 18.0;
        let center = origin
            + normal * (plane + INK_OFFSET)
            + right * ((left + right_edge) * 0.5)
            + up * ((bottom + top) * 0.5);
        let top_left = center + (up - right) * (4.5 * cell);
        for (row, mask) in APRIL_TAGS[id].into_iter().enumerate() {
            for column in 0..9 {
                let corner = top_left + (right * column as f32 - up * row as f32) * cell;
                let color = if mask & (1 << column) != 0 {
                    DARK
                } else {
                    LIGHT
                };
                mesh.quad(corner, right * cell, -up * cell, color);
            }
        }
    }
    Some(mesh.finish())
}

/// Repeating top-row code from the VEX GPS field strips. The bottom row is
/// complementary. Appendix A and Override assembly views 135, 142, 158, and
/// 165 establish the mount height, sequence, and ordering of the four faces.
pub(super) fn gps_strips(transform: Mat4) -> [Mesh; 4] {
    let gps = &crate::field_map::practice_map().gps;
    let code = gps.top_row();
    let column_width = (2.0 * gps.inner_wall_m) / gps.columns_per_strip as f32;
    std::array::from_fn(|index| {
        let strip = &gps.strips[index];
        let mut mesh = MarkerMesh::default();
        let right = field_vector(strip.column_tangent);
        let start = field_vector(strip.start_top_corner_m);
        let across = transform.transform_vector3(right * column_width);
        let down = Vec3::NEG_Y * gps.row_height_m;
        for column in 0..gps.columns_per_strip {
            let top = transform.transform_point3(start + right * (column_width * column as f32));
            let dark_top = code[(strip.phase + column) % code.len()];
            let colors = if dark_top {
                [DARK, LIGHT]
            } else {
                [LIGHT, DARK]
            };
            mesh.quad(top, across, down, colors[0]);
            mesh.quad(top + down, across, down, colors[1]);
        }
        mesh.finish()
    })
}

pub(super) fn practice_tags() -> Mesh {
    let family = &crate::field_map::practice_map().apriltag;
    let margin = f32::from(family.quiet_zone_cells());
    let mut mesh = MarkerMesh::default();
    for tag in &family.tags {
        let [top_left, top_right, _, bottom_left] = tag.corners_m.map(field_vector);
        let pitch = f32::from(family.width_at_border);
        let across = (top_right - top_left) / pitch;
        let down = (bottom_left - top_left) / pitch;
        let start = top_left + down.cross(across).normalize() * INK_OFFSET;
        let light_cells: Vec<_> = family.white_cells(tag).collect();
        for y in 0..family.total_width {
            for x in 0..family.total_width {
                let x_cell = f32::from(x) - margin;
                let y_cell = f32::from(y) - margin;
                let in_border = (0.0..pitch).contains(&x_cell) && (0.0..pitch).contains(&y_cell);
                let color = if !in_border || light_cells.contains(&[x_cell as u8, y_cell as u8]) {
                    LIGHT
                } else {
                    DARK
                };
                mesh.quad(start + across * x_cell + down * y_cell, across, down, color);
            }
        }
    }
    mesh.finish()
}

fn field_vector([x, y, z]: [f32; 3]) -> Vec3 {
    crate::scene::ground(x, y, z)
}

fn bounds(mut values: impl Iterator<Item = f32>) -> Option<(f32, f32)> {
    let first = values.next()?;
    Some(values.fold((first, first), |(lo, hi), value| {
        (lo.min(value), hi.max(value))
    }))
}

#[derive(Default)]
struct MarkerMesh {
    vertices: Vec<Vertex>,
    indices: Vec<u16>,
}

impl MarkerMesh {
    fn quad(&mut self, corner: Vec3, across: Vec3, down: Vec3, color: u32) {
        let first = self.vertices.len() as u16;
        self.vertices.extend(
            [
                corner,
                corner + down,
                corner + down + across,
                corner + across,
            ]
            .map(|p| Vertex::new2(p, Vec2::ZERO, rgb(color))),
        );
        self.indices
            .extend([0, 1, 2, 0, 2, 3].map(|offset| first + offset));
    }

    fn finish(self) -> Mesh {
        Mesh {
            vertices: self.vertices,
            indices: self.indices,
            texture: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cad_goal_mounts_accept_full_size_tag_faces() {
        let game = Model::bundled(include_bytes!("../../models/override.glb")).unwrap();
        for root in ["goal_short", "goal_alliance", "goal_tall"] {
            let mesh = goal_tags(&game, root, Vec3::ZERO, 0).unwrap();
            assert_eq!(mesh.indices.len(), 4 * 9 * 9 * 6);
            let cell = mesh.vertices[0]
                .position
                .distance(mesh.vertices[1].position);
            assert!((cell * 9.0 - 0.0317).abs() < 0.0001, "{root}");
        }
    }

    #[test]
    fn gps_matches_the_toggle_drawing() {
        let code = crate::field_map::practice_map().gps.top_row();
        // Bottom row of the Toggle Specifications elevation, left to right.
        let drawing = b"10010110011010100101010101100110";
        let expected = drawing.iter().map(|bit| *bit == b'1');
        assert!(code.iter().enumerate().any(|(start, _)| {
            expected
                .clone()
                .enumerate()
                .all(|(i, dark)| !code[(start + i) % code.len()] == dark)
        }));
    }
}
