//! 2026-2027 VEX V5 Override field geometry, goals, stacks, maps, and mirroring.

use ozton_math::{
    geometry::{DVec2, Pose},
    path::clearance::Footprint,
    uom::si::f64::{Angle, Length},
};

use crate::{
    Alliance, Field, FieldBoundary, FieldTransform, MotionMap, Perimeter, Setup, Side, Surface,
    SurfaceMap, Wall, pose_from_wall,
};

mod geometry;
mod goals;
pub mod pieces;
mod referee;
pub mod rules;
pub mod scoring;
#[cfg(feature = "simulation")]
pub mod simulation;

pub use geometry::{LoaderId, MIDFIELD_TAPE_POLYGON, StackId, ToggleId};
use goals::GOALS;
pub use goals::{Goal, GoalId, GoalKind};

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
            if (goal.center.abs() + DVec2::splat(Goal::HOUSING_WIDTH.value * 0.5))
                .cmpge(half)
                .any()
            {
                return None;
            }
            let riser = goal.kind.riser_height();
            if riser.value > 0.0 {
                let base = if goal.kind == GoalKind::Neutral {
                    let half = DVec2::splat(Goal::HOUSING_WIDTH.value * 0.5);
                    Surface::rectangle(goal.center - half, goal.center + half, riser)?
                } else {
                    goal.band(Goal::HOUSING_WIDTH, Length::default(), riser)?
                };
                if !map.add(base) {
                    return None;
                }
            }
            if !map.add(goal.band(Goal::UPPER_WIDTH, riser, goal.kind.height())?) {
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

impl crate::games::GameField for OverrideField {
    type Rules = rules::Rules;

    fn rules(&self) -> Self::Rules {
        rules::Rules
    }
}

#[cfg(test)]
mod tests;
