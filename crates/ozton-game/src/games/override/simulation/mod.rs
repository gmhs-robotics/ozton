//! V5RC Override, game manual v2.2 (December 3, 2026).
pub(crate) mod cad;
pub mod controls;
mod field_controls;
mod geometry;
pub(crate) mod inspection;
mod items;
mod layout;
pub mod loaders;
mod observations;
mod pieces;
mod placements;
mod referee;
mod rules;
#[cfg(feature = "scene")]
mod scene;
mod scoring;
mod season;
mod toggle;
mod visibility;
pub mod wire;

pub use referee::Judge;
use visibility::Stacks;

pub use crate::override_game::{
    Goal, GoalKind, LoaderId, MIDFIELD_TAPE_POLYGON, OverrideField, ToggleId,
};
use crate::{
    Field, Game,
    catalog::field,
    portable,
    simulation::{
        field::{
            Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldSpec,
            GamePieceKind, MatchMode, PinHalfColor, RobotScorePose, ScoreBreakdown, Snapshot,
            ToggleState,
        },
        games::{Layout, PERIMETER},
    },
};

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
pub(crate) const LAYOUTS: &[Layout] = &[MATCH, SKILLS, PERIMETER];
pub(crate) const HALF_EXTENTS_M: [f64; 2] = [portable::HALF_SPAN.value; 2];

pub(crate) fn for_route(route: &str) -> &'static Layout {
    if route.to_ascii_lowercase().contains("skills") {
        &SKILLS
    } else {
        &MATCH
    }
}

pub struct OverrideCompetitionField;

impl CompetitionField for OverrideCompetitionField {
    fn starts_at_rest(&self, spec: &FieldSpec) -> bool {
        // Jittered or edited placements may have lost their supports.
        *spec == self.build_spec(spec.mode)
    }
    fn default_alliance(&self, mode: MatchMode) -> Alliance {
        if is_skills(mode) {
            Alliance::Red
        } else {
            Alliance::Blue
        }
    }
    fn referee(&self) -> Option<Box<dyn crate::simulation::field::judging::Referee>> {
        Some(Box::new(self.new_referee()))
    }
    fn id(&self) -> &str {
        "override"
    }

    fn name(&self) -> &str {
        "VEX V5 Override (2026-2027)"
    }

    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        self.setup(mode)
    }

    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        pieces: &[DynamicPieceState],
        toggles: &[DynamicToggleState],
        robots: &[RobotScorePose],
        auton_phase: bool,
    ) -> Option<crate::simulation::field::ScoreRecord> {
        Some(
            self.score(Snapshot {
                field: spec,
                pieces,
                toggles,
                robots,
                auton_phase,
            })
            .into(),
        )
    }
}

impl Game for OverrideCompetitionField {
    type Mode = MatchMode;
    type Layout = FieldSpec;
    type Snapshot<'a> = Snapshot<'a>;
    type Score = ScoreBreakdown;
    type Frame<'a> = crate::simulation::field::judging::Frame<'a>;
    type Referee = Judge;

    fn new_referee(&self) -> Judge {
        Judge::default()
    }

    fn score(&self, state: Snapshot<'_>) -> ScoreBreakdown {
        scoring::score(
            state.field,
            state.pieces,
            state.toggles,
            state.robots,
            state.auton_phase,
        )
    }

    fn setup(&self, mode: MatchMode) -> FieldSpec {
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
            floor_material: crate::simulation::surfaces::FLOOR,
            wall_material: crate::simulation::surfaces::WALL,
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
}
fn is_skills(mode: MatchMode) -> bool {
    matches!(mode, MatchMode::CodingSkills | MatchMode::DriverSkills)
}
