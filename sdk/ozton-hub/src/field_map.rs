//! Shared optical references in field right, forward, up coordinates.
pub(crate) mod print;

use std::sync::LazyLock;

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub(crate) struct Identity {
    pub id: String,
    pub revision: u32,
}

#[derive(Deserialize)]
pub(crate) struct FieldMap {
    schema_version: u32,
    #[serde(flatten)]
    pub identity: Identity,
    pub gps: Gps,
    pub apriltag: AprilTags,
}

#[derive(Deserialize)]
pub(crate) struct Gps {
    pub inner_wall_m: f32,
    pub row_height_m: f32,
    pub columns_per_strip: usize,
    lfsr_seed: u8,
    lfsr_tap_mask: u8,
    pub strips: [Strip; 4],
}

#[derive(Deserialize)]
pub(crate) struct Strip {
    pub id: u8,
    pub phase: usize,
    pub start_top_corner_m: [f32; 3],
    pub column_tangent: [f32; 3],
    pub inward_normal: [f32; 3],
}

#[derive(Deserialize)]
pub(crate) struct AprilTags {
    pub family: String,
    robot_id_range: [u16; 2],
    pub width_at_border: u8,
    pub total_width: u8,
    bit_cells: Vec<[u8; 2]>,
    pub tags: Vec<Tag>,
}

#[derive(Deserialize)]
pub(crate) struct Tag {
    pub id: u16,
    code: String,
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

impl AprilTags {
    pub fn quiet_zone_cells(&self) -> u8 {
        (self.total_width - self.width_at_border) / 2
    }

    pub fn white_cells<'a>(&'a self, tag: &Tag) -> impl Iterator<Item = [u8; 2]> + 'a {
        let code = u64::from_str_radix(&tag.code, 16).expect("valid bundled AprilTag code");
        self.bit_cells
            .iter()
            .copied()
            .enumerate()
            .filter(move |(bit, _)| code & (1 << (35 - bit)) != 0)
            .map(|(_, cell)| cell)
    }
}

impl Tag {
    pub fn center_m(&self) -> [f32; 3] {
        let [top_left, _, bottom_right, _] = self.corners_m;
        std::array::from_fn(|axis| (top_left[axis] + bottom_right[axis]) / 2.0)
    }

    pub fn edge_m(&self) -> f32 {
        let [top_left, top_right, ..] = self.corners_m;
        top_left
            .into_iter()
            .zip(top_right)
            .map(|(left, right)| (left - right).powi(2))
            .sum::<f32>()
            .sqrt()
    }
}

pub(crate) fn practice_map() -> &'static FieldMap {
    static MAP: LazyLock<FieldMap> = LazyLock::new(|| {
        let map: FieldMap = serde_json::from_str(include_str!("../companion/field-map/v1.json"))
            .expect("valid bundled field map");
        assert_eq!(map.schema_version, 1);
        assert_eq!(map.apriltag.bit_cells.len(), 36);
        assert!(!map.apriltag.tags.is_empty());
        let [first_robot_id, last_robot_id] = map.apriltag.robot_id_range;
        assert!(first_robot_id <= last_robot_id);
        assert!(
            map.apriltag
                .tags
                .iter()
                .all(|tag| { !(first_robot_id..=last_robot_id).contains(&tag.id) })
        );
        map
    });
    &MAP
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn portable_wall_tags_fit_under_each_gps_strip() {
        let map = practice_map();
        let tags = &map.apriltag;
        assert_eq!(
            tags.tags.iter().map(|tag| tag.id).collect::<Vec<_>>(),
            (100..=107).collect::<Vec<_>>()
        );
        assert_eq!(tags.robot_id_range, [200, 255]);
        let printed_width_ratio = f32::from(tags.total_width) / f32::from(tags.width_at_border);
        for strip in &map.gps.strips {
            let axis = strip
                .inward_normal
                .iter()
                .position(|&normal| normal != 0.0)
                .unwrap();
            let plane = strip.start_top_corner_m[axis];
            let strip_bottom = strip.start_top_corner_m[2] - 2.0 * map.gps.row_height_m;
            let wall_tags: Vec<_> = tags
                .tags
                .iter()
                .filter(|tag| {
                    tag.corners_m
                        .iter()
                        .all(|corner| (corner[axis] - plane).abs() < 1e-6)
                })
                .collect();
            assert_eq!(wall_tags.len(), 2, "strip {}", strip.id);
            for tag in wall_tags {
                let printed_half_width = tag.edge_m() * printed_width_ratio / 2.0;
                let height = tag.center_m()[2];
                assert!(height - printed_half_width > 0.0, "tag {}", tag.id);
                assert!(height + printed_half_width < strip_bottom, "tag {}", tag.id);
            }
        }
    }
}
