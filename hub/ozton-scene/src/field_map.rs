//! Shared stock VEX GPS field reference in field right, forward, up coordinates.

use std::sync::LazyLock;

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Identity {
    pub id: String,
    pub revision: u32,
}

#[derive(Deserialize)]
pub struct FieldMap {
    pub schema_version: u32,
    #[serde(flatten)]
    pub identity: Identity,
    pub gps: Gps,
    pub apriltag: AprilTags,
}

#[derive(Deserialize)]
pub struct Gps {
    pub inner_wall_m: f32,
    pub strip_top_m: f32,
    pub row_height_m: f32,
    pub columns_per_strip: usize,
    pub lfsr_seed: u8,
    pub lfsr_tap_mask: u8,
    pub strips: [Strip; 4],
}

#[derive(Deserialize)]
pub struct Strip {
    pub id: u8,
    pub phase: usize,
    pub start_top_corner_m: [f32; 3],
    pub column_tangent: [f32; 3],
    pub inward_normal: [f32; 3],
}

#[derive(Deserialize)]
pub struct AprilTags {
    pub family: String,
    pub robot_id_range: [u16; 2],
    pub width_at_border: u8,
    pub total_width: u8,
    pub bit_cells: Vec<[u8; 2]>,
    pub tags: Vec<Tag>,
}

#[derive(Deserialize)]
pub struct Tag {
    #[allow(dead_code)]
    pub id: u16,
    #[allow(dead_code)]
    code: String,
    #[allow(dead_code)]
    pub corners_m: [[f32; 3]; 4],
}

impl Gps {
    pub fn top_row(&self) -> [bool; 510] {
        let mut state = self.lfsr_seed;
        let mut columns = [false; 510];
        for pair in columns.as_chunks_mut::<2>().0 {
            pair[0] = state & 1 != 0;
            pair[1] = !pair[0];
            let next = ((state & self.lfsr_tap_mask).count_ones() & 1) as u8;
            state = (state >> 1) | (next << 7);
        }
        columns
    }
}

pub fn field_map() -> &'static FieldMap {
    static MAP: LazyLock<FieldMap> = LazyLock::new(|| {
        let map: FieldMap =
            serde_json::from_str(include_str!("../../../assets/field-map/v1.json"))
                .expect("valid bundled field map");
        assert_eq!(map.schema_version, 1);
        assert_eq!(map.apriltag.family, "tag36h11");
        assert_eq!(map.apriltag.width_at_border, 8);
        assert_eq!(map.apriltag.total_width, 10);
        assert_eq!(map.apriltag.bit_cells.len(), 36);
        assert!(
            map.apriltag.tags.is_empty(),
            "active field map uses stock GPS strips without field AprilTags"
        );
        for (index, strip) in map.gps.strips.iter().enumerate() {
            assert_eq!(strip.id as usize, index + 1);
            let norm_sq: f32 = strip.inward_normal.iter().map(|v| v * v).sum();
            assert!((norm_sq - 1.0).abs() < 1e-5);
        }
        let [first_robot_id, last_robot_id] = map.apriltag.robot_id_range;
        assert!(first_robot_id <= last_robot_id);
        map
    });
    &MAP
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stock_gps_map_covers_all_four_walls_without_field_apriltags() {
        let map = field_map();
        assert_eq!(map.identity.id, "ozton-vex-gps");
        assert_eq!(map.identity.revision, 1);
        assert!(map.apriltag.tags.is_empty());
        assert_eq!(map.apriltag.robot_id_range, [200, 255]);
        assert_eq!(map.apriltag.width_at_border, 8);
        assert_eq!(map.apriltag.total_width, 10);

        let ids: Vec<_> = map.gps.strips.iter().map(|s| s.id).collect();
        assert_eq!(ids, vec![1, 2, 3, 4]);
        for (i, strip) in map.gps.strips.iter().enumerate() {
            let next = &map.gps.strips[(i + 1) % 4];
            // Adjacent walls must be orthogonal and inward normals unit-length.
            let dot: f32 = strip
                .inward_normal
                .iter()
                .zip(next.inward_normal)
                .map(|(a, b)| a * b)
                .sum();
            assert!(dot.abs() < 1e-6, "strip {} vs {}", strip.id, next.id);
            let norm_sq: f32 = strip.inward_normal.iter().map(|v| v * v).sum();
            assert!((norm_sq - 1.0).abs() < 1e-6, "strip {}", strip.id);
            assert!(strip.phase < 510, "strip {}", strip.id);
        }
    }
}
