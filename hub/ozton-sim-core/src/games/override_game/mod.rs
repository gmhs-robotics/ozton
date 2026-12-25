//! V5RC Override, game manual v2.2 (December 3, 2026).
mod geometry;
pub(super) mod inspection;
mod layout;
pub mod loaders;
mod placements;
mod referee;
mod rules;
mod scoring;
mod stacks;
#[cfg(test)]
mod tests;
mod toggle;
pub mod wire;
use ozton_field::{Field, override_game::OverrideField, portable};
use stacks::Stacks;

use super::Layout;
use crate::engineering::field;
pub const MATCH: Layout = Layout {
    id: "override_match",
    label: "Override Match",
    aliases: &["", "override", "match"],
    mode: MatchMode::HeadToHead,
    create: || Box::new(OverrideCompetitionField),
};
pub const SKILLS: Layout = Layout {
    id: "override_skills",
    label: "Override Skills",
    aliases: &["skills"],
    mode: MatchMode::CodingSkills,
    create: || Box::new(OverrideCompetitionField),
};
pub(super) const LAYOUTS: &[Layout] = &[MATCH, SKILLS, super::PERIMETER];
pub(super) const HALF_EXTENTS_M: [f64; 2] = [portable::HALF_SPAN.value; 2];

pub(super) fn for_route(route: &str) -> &'static Layout {
    if route.to_ascii_lowercase().contains("skills") {
        &SKILLS
    } else {
        &MATCH
    }
}

use crate::field::{
    Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldSpec, GamePieceKind,
    MatchMode, PinHalfColor, RobotScorePose, ScoreBreakdown, ToggleState,
};

pub struct OverrideCompetitionField;

impl CompetitionField for OverrideCompetitionField {
    fn default_alliance(&self, mode: MatchMode) -> Alliance {
        if is_skills(mode) {
            Alliance::Red
        } else {
            Alliance::Blue
        }
    }
    fn referee(&self) -> Option<Box<dyn crate::field::judging::Referee>> {
        Some(Box::<referee::Judge>::default())
    }
    fn id(&self) -> &str {
        "override"
    }

    fn name(&self) -> &str {
        "VEX V5 Override (2026-2027)"
    }

    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        let layout = if is_skills(mode) {
            OverrideField::SKILLS_PORTABLE
        } else {
            OverrideField::MATCH_PORTABLE
        };
        let (_, _, height) = layout.perimeter().dimensions();
        let mut field = FieldSpec {
            id: match mode {
                MatchMode::CodingSkills | MatchMode::DriverSkills => SKILLS.id.into(),
                _ => MATCH.id.into(),
            },
            name: self.name().into(),
            mode,
            half_extents_m: HALF_EXTENTS_M,
            wall_height_m: height.value,
            wall_thickness_m: portable::WALL_THICKNESS.value,
            floor_material: crate::engineering::surfaces::FLOOR,
            wall_material: crate::engineering::surfaces::WALL,
            floor_restitution: field::FLOOR_RESTITUTION,
            static_obstacles: Vec::new(),
            goals: Vec::new(),
            toggles: Vec::new(),
            zones: Vec::new(),
            pieces: Vec::new(),
        };
        layout::populate(&mut field, layout);
        loaders::install(&mut field);
        field
    }

    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        pieces: &[DynamicPieceState],
        toggles: &[DynamicToggleState],
        robots: &[RobotScorePose],
        auton_phase: bool,
    ) -> Option<ScoreBreakdown> {
        Some(scoring::score(spec, pieces, toggles, robots, auton_phase))
    }
}
fn is_skills(mode: MatchMode) -> bool {
    matches!(mode, MatchMode::CodingSkills | MatchMode::DriverSkills)
}
