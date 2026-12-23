use ozton_math::{
    geometry::{DVec2, Pose, rotation, wrap_heading},
    qty,
    uom::si::f64::{Angle, Length},
};

use crate::{Alliance, Surface, catalog::override_field as dimensions};

/// Static Override goal ownership.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum GoalKind {
    Red,
    Blue,
    Neutral,
    Midfield,
}

impl GoalKind {
    pub const fn alliance(self) -> Option<Alliance> {
        match self {
            Self::Red => Some(Alliance::Red),
            Self::Blue => Some(Alliance::Blue),
            Self::Neutral | Self::Midfield => None,
        }
    }

    pub const fn height(self) -> Length {
        match self {
            Self::Red | Self::Blue => qty!((dimensions::GOAL_ALLIANCE_TOP_MM) mm),
            Self::Neutral => qty!((dimensions::GOAL_NEUTRAL_TOP_MM) mm),
            Self::Midfield => qty!((dimensions::GOAL_MIDFIELD_TOP_MM) mm),
        }
    }

    pub const fn riser_height(self) -> Length {
        match self {
            Self::Red | Self::Blue => qty!(0 mm),
            Self::Neutral => qty!((dimensions::GOAL_NEUTRAL_RISER_MM) mm),
            Self::Midfield => qty!((dimensions::GOAL_MIDFIELD_RISER_MM) mm),
        }
    }
}

/// Stable identity for the nine Override goals.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum GoalId {
    NorthWest,
    NorthEast,
    WestNorth,
    EastNorth,
    Midfield,
    WestSouth,
    EastSouth,
    SouthWest,
    SouthEast,
}

impl GoalId {
    pub const ALL: [Self; 9] = [
        Self::NorthWest,
        Self::NorthEast,
        Self::WestNorth,
        Self::EastNorth,
        Self::Midfield,
        Self::WestSouth,
        Self::EastSouth,
        Self::SouthWest,
        Self::SouthEast,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::NorthWest => "north_west",
            Self::NorthEast => "north_east",
            Self::WestNorth => "west_north",
            Self::EastNorth => "east_north",
            Self::Midfield => "midfield",
            Self::WestSouth => "west_south",
            Self::EastSouth => "east_south",
            Self::SouthWest => "south_west",
            Self::SouthEast => "south_east",
        }
    }

    pub const fn quadrant(self) -> Option<&'static str> {
        match self {
            Self::NorthWest | Self::NorthEast => Some(super::ToggleId::North.quadrant()),
            Self::WestNorth | Self::WestSouth => Some(super::ToggleId::West.quadrant()),
            Self::EastNorth | Self::EastSouth => Some(super::ToggleId::East.quadrant()),
            Self::SouthWest | Self::SouthEast => Some(super::ToggleId::South.quadrant()),
            Self::Midfield => None,
        }
    }
}

/// Surveyed goal housing in centered field coordinates (metres).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goal {
    pub id: GoalId,
    pub center: DVec2,
    pub kind: GoalKind,
}

impl Goal {
    pub const UPPER_WIDTH: Length = qty!((dimensions::GOAL_UPPER_WIDTH_MM) mm);
    pub const HOUSING_WIDTH: Length = qty!((dimensions::GOAL_HOUSING_WIDTH_MM) mm);

    const fn new(id: GoalId, x_m: f64, y_m: f64, kind: GoalKind) -> Self {
        Self {
            id,
            center: DVec2::new(x_m, y_m),
            kind,
        }
    }

    pub(super) fn initial_pin(self) -> Option<Surface> {
        let half = DVec2::splat(qty!((dimensions::LOCATOR_HALF_WIDTH_MM) mm).value);
        Surface::rectangle(
            self.center - half,
            self.center + half,
            qty!((dimensions::LOCATOR_HEIGHT_MM) mm),
        )?
        .with_base_height(self.kind.height())
    }

    pub fn footprint(self) -> Option<Surface> {
        self.band(Self::HOUSING_WIDTH, Length::default(), self.kind.height())
    }

    pub fn docking_pose(self, heading: Angle, robot_reference: DVec2) -> Option<Pose> {
        if !self.center.is_finite() || !heading.value.is_finite() || !robot_reference.is_finite() {
            return None;
        }
        let heading = wrap_heading(heading);
        Some(Pose::new(
            self.center - rotation(heading).rotate(robot_reference),
            heading,
        ))
    }

    pub fn approach_pose(
        self,
        heading: Angle,
        standoff: Length,
        robot_reference: DVec2,
    ) -> Option<Pose> {
        if !standoff.value.is_finite() {
            return None;
        }
        let mut pose = self.docking_pose(heading, robot_reference)?;
        pose.position -= ozton_math::geometry::direction(pose.heading) * standoff.value;
        Some(pose)
    }

    pub(super) fn band(self, width: Length, bottom: Length, top: Length) -> Option<Surface> {
        let a = 0.5 * width.value;
        let b = a * (core::f64::consts::SQRT_2 - 1.0);
        let vertices = [
            DVec2::new(a, b),
            DVec2::new(b, a),
            DVec2::new(-b, a),
            DVec2::new(-a, b),
            DVec2::new(-a, -b),
            DVec2::new(-b, -a),
            DVec2::new(b, -a),
            DVec2::new(a, -b),
        ];
        Surface::polygon(&vertices.map(|offset| self.center + offset), top - bottom)?
            .with_base_height(bottom)
    }
}

pub(super) const GOALS: [Goal; 9] = {
    let (a, b) = (
        dimensions::GOAL_NEAR_OFFSET_M,
        dimensions::GOAL_FAR_OFFSET_M,
    );
    [
        Goal::new(GoalId::NorthWest, -a, b, GoalKind::Neutral),
        Goal::new(GoalId::NorthEast, a, b, GoalKind::Blue),
        Goal::new(GoalId::WestNorth, -b, a, GoalKind::Neutral),
        Goal::new(GoalId::EastNorth, b, a, GoalKind::Blue),
        Goal::new(GoalId::Midfield, 0.0, 0.0, GoalKind::Midfield),
        Goal::new(GoalId::WestSouth, -b, -a, GoalKind::Red),
        Goal::new(GoalId::EastSouth, b, -a, GoalKind::Neutral),
        Goal::new(GoalId::SouthWest, -a, -b, GoalKind::Red),
        Goal::new(GoalId::SouthEast, a, -b, GoalKind::Neutral),
    ]
};
