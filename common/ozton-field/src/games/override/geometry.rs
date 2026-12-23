use ozton_math::{geometry::DVec2, qty};

use crate::{
    catalog::{field, loader, override_field as dimensions, toggle},
    portable,
};

/// Inner edge of the white midfield tape.
pub const MIDFIELD_TAPE_POLYGON: [[f64; 2]; 4] = {
    let edge = field::MIDFIELD_TAPE_EDGE_M;
    [[edge, 0.0], [0.0, edge], [-edge, 0.0], [0.0, -edge]]
};

/// Named Override starting pin/cup stacks (Appendix A, 2026-04-27).
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum StackId {
    NorthEastInner,
    NorthEastOuter,
    SouthWestInner,
    SouthWestOuter,
    NorthMid,
    SouthMid,
    EastMid,
    WestMid,
    NorthWestCrossInner,
    NorthWestCrossOuter,
    SouthEastCrossInner,
    SouthEastCrossOuter,
}

impl StackId {
    pub const fn position(self) -> DVec2 {
        let a = dimensions::GOAL_NEAR_OFFSET_M;
        let b = dimensions::GOAL_FAR_OFFSET_M;
        match self {
            Self::NorthEastInner => DVec2::new(a, a),
            Self::NorthEastOuter => DVec2::new(b, b),
            Self::SouthWestInner => DVec2::new(-a, -a),
            Self::SouthWestOuter => DVec2::new(-b, -b),
            Self::NorthMid => DVec2::new(0.0, a),
            Self::SouthMid => DVec2::new(0.0, -a),
            Self::EastMid => DVec2::new(a, 0.0),
            Self::WestMid => DVec2::new(-a, 0.0),
            Self::NorthWestCrossInner => DVec2::new(-a, a),
            Self::NorthWestCrossOuter => DVec2::new(-b, b),
            Self::SouthEastCrossInner => DVec2::new(a, -a),
            Self::SouthEastCrossOuter => DVec2::new(b, -b),
        }
    }
}

/// Perimeter toggle bars.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum ToggleId {
    North,
    South,
    East,
    West,
}

impl ToggleId {
    pub const ALL: [Self; 4] = [Self::North, Self::South, Self::East, Self::West];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::North => "north",
            Self::South => "south",
            Self::East => "east",
            Self::West => "west",
        }
    }

    pub const fn quadrant(self) -> &'static str {
        match self {
            Self::North => "blue_north",
            Self::South => "red_south",
            Self::East => "blue_east",
            Self::West => "red_west",
        }
    }

    pub const fn normal(self) -> DVec2 {
        match self {
            Self::North => DVec2::Y,
            Self::South => DVec2::NEG_Y,
            Self::East => DVec2::X,
            Self::West => DVec2::NEG_X,
        }
    }

    pub fn axle(self) -> [f64; 3] {
        let [x, y] = (self.position() + self.normal() * toggle::OUTBOARD_OFFSET_M).to_array();
        [x, y, toggle::AXLE_HEIGHT_M]
    }

    pub const fn position(self) -> DVec2 {
        let wall = portable::HALF_SPAN.value;
        match self {
            Self::North => DVec2::new(0.0, wall),
            Self::South => DVec2::new(0.0, -wall),
            Self::East => DVec2::new(wall, 0.0),
            Self::West => DVec2::new(-wall, 0.0),
        }
    }
}

/// Match loader stations.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum LoaderId {
    EastNorth,
    EastSouth,
    WestNorth,
    WestSouth,
}

impl LoaderId {
    pub const ALL: [Self; 4] = [
        Self::WestSouth,
        Self::WestNorth,
        Self::EastSouth,
        Self::EastNorth,
    ];

    pub const fn zone_id(self) -> &'static str {
        match self {
            Self::WestSouth => "load_west_south",
            Self::WestNorth => "load_west_north",
            Self::EastSouth => "load_east_south",
            Self::EastNorth => "load_east_north",
        }
    }

    pub const fn center_m(self) -> [f64; 2] {
        match self {
            Self::WestSouth => [-loader::X, -loader::Y],
            Self::WestNorth => [-loader::X, loader::Y],
            Self::EastSouth => [loader::X, -loader::Y],
            Self::EastNorth => [loader::X, loader::Y],
        }
    }

    /// Outer edges of the colored tape bounding the loading zone.
    pub fn loading_zone(self, [half_x, half_y]: [f64; 2]) -> [[f64; 2]; 4] {
        let [cx, cy] = self.center_m();
        let inner_x = cx.signum() * field::LOAD_ZONE_INNER_X_M;
        let inner_y = cy.signum() * field::LOAD_ZONE_INNER_Y_M;
        let wall_x = cx.signum() * half_x;
        let wall_y = cy.signum() * half_y;
        [
            [inner_x, inner_y],
            [wall_x, inner_y],
            [wall_x, wall_y],
            [inner_x, wall_y],
        ]
    }

    pub const fn position(self) -> DVec2 {
        let wall = portable::HALF_SPAN.value;
        let edge = wall - qty!((dimensions::LOADER_CORNER_OFFSET_MM) mm).value;
        match self {
            Self::EastNorth => DVec2::new(wall, edge),
            Self::EastSouth => DVec2::new(wall, -edge),
            Self::WestNorth => DVec2::new(-wall, edge),
            Self::WestSouth => DVec2::new(-wall, -edge),
        }
    }
}
