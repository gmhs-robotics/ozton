//! Shared stock VEX GPS field reference in field right, forward, up coordinates.

use std::borrow::Cow;

use ozton_game::catalog::vision;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Identity {
    pub id: Cow<'static, str>,
    pub revision: u32,
}

pub struct FieldMap {
    pub schema_version: u32,
    pub identity: Identity,
    pub gps: Gps,
    pub apriltag: AprilTags,
}

pub struct Gps {
    pub inner_wall_m: f32,
    pub strip_top_m: f32,
    pub row_height_m: f32,
    pub columns_per_strip: usize,
    pub lfsr_seed: u8,
    pub lfsr_tap_mask: u8,
    pub strips: [Strip; 4],
}

pub struct Strip {
    pub id: u8,
    pub phase: usize,
    pub start_top_corner_m: [f32; 3],
    pub column_tangent: [f32; 3],
    pub inward_normal: [f32; 3],
}

// tag36h11 entries 200...255 from AprilRobotics apriltag v3.4.5, tag36h11.c.
// Copyright 2013–2016 The Regents of the University of Michigan.
// The full redistribution notice is bundled in apriltag-LICENSE.txt.
#[rustfmt::skip]
pub const ROBOT_TAG_CODES: [u64; 56] = [
    0x99f2532ad, 0xe50ec71b4, 0x5df0a36e8, 0x4934e4cea,
    0xe34a0b4bd, 0xb7b26b588, 0x0f255118d, 0xd0c8fa31e,
    0x06a50c94f, 0xf28aa9f06, 0x131d194d8, 0x622e3da79,
    0xac7478303, 0xc8f2521d7, 0x6c9c881f5, 0x49e38b60a,
    0x513d8df65, 0xd7c2b0785, 0x9f6f9d75a, 0x9f6966020,
    0x1e1a54e33, 0xc04d63419, 0x946e04cd7, 0x1bdac5902,
    0x56469b830, 0xffad59569, 0x86970e7d8, 0x8a4b41e12,
    0xad4688e3b, 0x85f8f5df4, 0xd833a0893, 0x2a36fdd7c,
    0xd6a857cf2, 0x8829bc35c, 0x5e50d79bc, 0xfbb8035e4,
    0xc1a95bebf, 0x036b0baf8, 0xe0da964ea, 0xb6483689b,
    0x7c8e2f4c1, 0x5b856a23b, 0x2fc183995, 0xe914b6d70,
    0xb31041969, 0x1bb478493, 0x063e2b456, 0xf2a082b9c,
    0x8e5e646ea, 0x08172f8f6, 0x0dacd923e, 0xe5dcf0e2e,
    0xbf9446bae, 0x4822d50d1, 0x26e710bf5, 0xb90ba2a24,
];

pub struct AprilTags {
    pub family: &'static str,
    pub robot_id_range: [u16; 2],
    pub width_at_border: u8,
    pub total_width: u8,
    pub bit_cells: [[u8; 2]; 36],
    pub tags: &'static [Tag],
}

pub struct Tag {
    #[allow(dead_code)]
    pub id: u16,
    #[allow(dead_code)]
    code: &'static str,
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

const fn strips() -> [Strip; 4] {
    let mut result = [const {
        Strip {
            id: 0,
            phase: 0,
            start_top_corner_m: [0.0; 3],
            column_tangent: [0.0; 3],
            inward_normal: [0.0; 3],
        }
    }; 4];
    let mut index = 0;
    while index < result.len() {
        let (id, phase, start, tangent, inward) = vision::STRIPS[index];
        assert!(id == index as i64 + 1 && phase >= 0 && phase < 510);
        assert!(norm_squared(inward) == 1.0 && norm_squared(tangent) == 1.0);
        result[index] = Strip {
            id: id as u8,
            phase: phase as usize,
            start_top_corner_m: vector(start),
            column_tangent: vector(tangent),
            inward_normal: vector(inward),
        };
        index += 1;
    }
    result
}

const fn norm_squared([x, y, z]: [f64; 3]) -> f64 {
    x * x + y * y + z * z
}

const fn vector([x, y, z]: [f64; 3]) -> [f32; 3] {
    [x as f32, y as f32, z as f32]
}

const fn cells() -> [[u8; 2]; 36] {
    let mut cells = [[0; 2]; 36];
    let mut index = 0;
    while index < cells.len() {
        let [x, y] = vision::BIT_CELLS[index];
        assert!(x > 0 && x < vision::WIDTH_AT_BORDER - 1);
        assert!(y > 0 && y < vision::WIDTH_AT_BORDER - 1);
        cells[index] = [x as u8, y as u8];
        index += 1;
    }
    cells
}

static MAP: FieldMap = {
    assert!(vision::SCHEMA_VERSION == 1);
    assert!(vision::STRIPS.len() == 4 && vision::BIT_CELLS.len() == 36);
    assert!(vision::WIDTH_AT_BORDER == 8 && vision::TOTAL_WIDTH == 10);
    let [first, last] = vision::ROBOT_ID_RANGE;
    assert!(first >= 0 && first <= last && last <= u16::MAX as i64);
    FieldMap {
        schema_version: vision::SCHEMA_VERSION as u32,
        identity: Identity {
            id: Cow::Borrowed(vision::ID),
            revision: vision::REVISION as u32,
        },
        gps: Gps {
            inner_wall_m: vision::INNER_WALL_M as f32,
            strip_top_m: vision::STRIP_TOP_M as f32,
            row_height_m: vision::ROW_HEIGHT_M as f32,
            columns_per_strip: vision::COLUMNS_PER_STRIP as usize,
            lfsr_seed: vision::LFSR_SEED as u8,
            lfsr_tap_mask: vision::LFSR_TAP_MASK as u8,
            strips: strips(),
        },
        apriltag: AprilTags {
            family: vision::FAMILY,
            robot_id_range: [first as u16, last as u16],
            width_at_border: vision::WIDTH_AT_BORDER as u8,
            total_width: vision::TOTAL_WIDTH as u8,
            bit_cells: cells(),
            tags: &[],
        },
    }
};

pub fn field_map() -> &'static FieldMap {
    &MAP
}
