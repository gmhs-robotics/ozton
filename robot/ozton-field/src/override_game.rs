//! 2026-2027 VEX V5 Override field geometry, goals, stacks, maps, and mirroring.

use ozton_math::{
    geometry::{DVec2, Pose, rotation, wrap_heading},
    path::clearance::Footprint,
    qty,
    uom::si::f64::{Angle, Length},
};

use crate::{
    Alliance, Field, FieldBoundary, FieldTransform, MotionMap, Perimeter, Setup, Side, Surface,
    SurfaceMap, Wall, pose_from_wall,
};

/// Complete 2026-2027 Override field configuration: perimeter + Match/Skills setup.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverrideField {
    pub perimeter: Perimeter,
    pub setup: Setup,
}

impl OverrideField {
    pub const MATCH_PORTABLE: Self = Self::new(Perimeter::Portable, Setup::Match);
    pub const MATCH_METAL: Self = Self::new(Perimeter::Metal, Setup::Match);
    pub const SKILLS_PORTABLE: Self = Self::new(Perimeter::Portable, Setup::Skills);
    pub const SKILLS_METAL: Self = Self::new(Perimeter::Metal, Setup::Skills);

    pub const fn new(perimeter: Perimeter, setup: Setup) -> Self {
        Self { perimeter, setup }
    }

    pub fn contact_bounds(self) -> Option<FieldBoundary> {
        self.perimeter.contact_bounds()
    }

    pub fn surface_map(self) -> Option<SurfaceMap> {
        let half = self.contact_bounds()?.half_extents();
        let mut map = self.perimeter.surface_map()?;
        for &goal in self.goals() {
            if (goal.center.abs() + DVec2::splat(qty!(71.25 mm).value))
                .cmpge(half)
                .any()
            {
                return None;
            }
            let riser = goal.kind.riser_height();
            if riser.value > 0.0 {
                let base = if goal.kind == GoalKind::Neutral {
                    let half = DVec2::splat(qty!(71.25 mm).value);
                    Surface::rectangle(goal.center - half, goal.center + half, riser)?
                } else {
                    goal.band(qty!(142.5 mm), Length::default(), riser)?
                };
                if !map.add(base) {
                    return None;
                }
            }
            if !map.add(goal.band(qty!(115.65 mm), riser, goal.kind.height())?) {
                return None;
            }
            if self.setup == Setup::Match
                && matches!(goal.kind, GoalKind::Neutral | GoalKind::Midfield)
                && !map.add(goal.initial_pin()?)
            {
                return None;
            }
        }
        Some(map)
    }

    pub fn motion_map(self) -> Option<MotionMap> {
        let mut map = MotionMap::new();
        for &goal in self.goals() {
            map.add(goal.footprint()?);
        }
        Some(map)
    }

    pub const fn goals(self) -> &'static [Goal; 9] {
        &GOALS
    }

    pub const fn goal(self, id: GoalId) -> Goal {
        match id {
            GoalId::NorthWest => GOALS[0],
            GoalId::NorthEast => GOALS[1],
            GoalId::WestNorth => GOALS[2],
            GoalId::EastNorth => GOALS[3],
            GoalId::Midfield => GOALS[4],
            GoalId::WestSouth => GOALS[5],
            GoalId::EastSouth => GOALS[6],
            GoalId::SouthWest => GOALS[7],
            GoalId::SouthEast => GOALS[8],
        }
    }

    pub const fn stack(self, id: StackId) -> DVec2 {
        id.position()
    }

    pub const fn toggle(self, id: ToggleId) -> DVec2 {
        id.position()
    }

    pub const fn loader(self, id: LoaderId) -> DVec2 {
        id.position()
    }

    pub fn pose_from_wall(
        self,
        wall: Wall,
        wall_gap: Length,
        cross_gap: Length,
        heading: Angle,
        footprint: Footprint,
    ) -> Option<Pose> {
        pose_from_wall(
            self.contact_bounds()?,
            wall,
            wall_gap,
            cross_gap,
            heading,
            footprint,
        )
    }

    /// Canonical Override mirroring between `(base_alliance, base_side)` and `(target_alliance, target_side)`:
    /// - Opposite alliance -> 180-degree field rotation
    /// - Opposite side -> reflection across the main diagonal `y = x`
    pub const fn transform(
        base_alliance: Alliance,
        base_side: Side,
        target_alliance: Alliance,
        target_side: Side,
    ) -> FieldTransform {
        let same_alliance = matches!(
            (base_alliance, target_alliance),
            (Alliance::Red, Alliance::Red) | (Alliance::Blue, Alliance::Blue)
        );
        let same_side = matches!(
            (base_side, target_side),
            (Side::Left, Side::Left) | (Side::Right, Side::Right)
        );
        match (same_alliance, same_side) {
            (true, true) => FieldTransform::Identity,
            (false, true) => FieldTransform::Rotate180,
            (true, false) => FieldTransform::ReflectDiagonal,
            (false, false) => FieldTransform::ReflectAntiDiagonal,
        }
    }
}

impl Field for OverrideField {
    fn perimeter(&self) -> Perimeter {
        self.perimeter
    }
    fn setup(&self) -> Setup {
        self.setup
    }
    fn surface_map(&self) -> Option<SurfaceMap> {
        OverrideField::surface_map(*self)
    }
    fn motion_map(&self) -> Option<MotionMap> {
        OverrideField::motion_map(*self)
    }
}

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
            Self::Red | Self::Blue => qty!(82.5 mm),
            Self::Neutral => qty!(146.5 mm),
            Self::Midfield => qty!(222.7 mm),
        }
    }

    const fn riser_height(self) -> Length {
        match self {
            Self::Red | Self::Blue => qty!(0 mm),
            Self::Neutral => qty!(64 mm),
            Self::Midfield => qty!(140.2 mm),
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
}

/// Surveyed goal housing in centered field coordinates (metres).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goal {
    pub id: GoalId,
    pub center: DVec2,
    pub kind: GoalKind,
}

impl Goal {
    pub const HOUSING_WIDTH: Length = qty!(142.5 mm);

    const fn from_drawing(id: GoalId, x_mm: f64, y_mm: f64, kind: GoalKind) -> Self {
        const CENTER_MM: f64 = 1783.2;
        Self {
            id,
            center: DVec2::new((x_mm - CENTER_MM) * 0.001, (y_mm - CENTER_MM) * 0.001),
            kind,
        }
    }

    fn initial_pin(self) -> Option<Surface> {
        let half = DVec2::splat(qty!(23.8 mm).value);
        Surface::rectangle(self.center - half, self.center + half, qty!(82.5 mm))?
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

    fn band(self, width: Length, bottom: Length, top: Length) -> Option<Surface> {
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
        let a = qty!(598.1 mm).value;
        let b = qty!(1196.1 mm).value;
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
    pub const fn position(self) -> DVec2 {
        let wall = qty!(1783.2 mm).value;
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
    pub const fn position(self) -> DVec2 {
        let wall = qty!(1783.2 mm).value;
        let edge = wall - qty!(290.6 mm).value;
        match self {
            Self::EastNorth => DVec2::new(wall, edge),
            Self::EastSouth => DVec2::new(wall, -edge),
            Self::WestNorth => DVec2::new(-wall, edge),
            Self::WestSouth => DVec2::new(-wall, -edge),
        }
    }
}

const GOALS: [Goal; 9] = [
    Goal::from_drawing(GoalId::NorthWest, 1185.1, 2979.3, GoalKind::Neutral),
    Goal::from_drawing(GoalId::NorthEast, 2381.3, 2979.3, GoalKind::Blue),
    Goal::from_drawing(GoalId::WestNorth, 587.1, 2381.3, GoalKind::Neutral),
    Goal::from_drawing(GoalId::EastNorth, 2979.3, 2381.3, GoalKind::Blue),
    Goal::from_drawing(GoalId::Midfield, 1783.2, 1783.2, GoalKind::Midfield),
    Goal::from_drawing(GoalId::WestSouth, 587.1, 1185.1, GoalKind::Red),
    Goal::from_drawing(GoalId::EastSouth, 2979.3, 1185.1, GoalKind::Neutral),
    Goal::from_drawing(GoalId::SouthWest, 1185.1, 587.1, GoalKind::Red),
    Goal::from_drawing(GoalId::SouthEast, 2381.3, 587.1, GoalKind::Neutral),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn override_mirroring_maps_blue_right_to_all_four_corners() {
        let field = OverrideField::MATCH_PORTABLE;
        let east_north = field.goal(GoalId::EastNorth).center;
        let north_east = field.goal(GoalId::NorthEast).center;
        let west_south = field.goal(GoalId::WestSouth).center;
        let south_west = field.goal(GoalId::SouthWest).center;

        let t_blue_left =
            OverrideField::transform(Alliance::Blue, Side::Right, Alliance::Blue, Side::Left);
        let t_red_right =
            OverrideField::transform(Alliance::Blue, Side::Right, Alliance::Red, Side::Right);
        let t_red_left =
            OverrideField::transform(Alliance::Blue, Side::Right, Alliance::Red, Side::Left);

        assert!((t_blue_left.point(east_north) - north_east).length() < 1e-9);
        assert!((t_red_right.point(east_north) - west_south).length() < 1e-9);
        assert!((t_red_left.point(east_north) - south_west).length() < 1e-9);
    }

    #[test]
    fn exposes_all_goals_and_stacks() {
        let field = OverrideField::MATCH_PORTABLE;
        assert_eq!(field.goals().len(), GoalId::ALL.len());
        let ne = field.stack(StackId::NorthEastInner);
        assert!((ne.x - qty!(598.1 mm).value).abs() < 1e-9);
        assert!((ne.y - qty!(598.1 mm).value).abs() < 1e-9);
    }
}
