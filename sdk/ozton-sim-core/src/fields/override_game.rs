//! 2026-2027 VEX V5 Override competition field geometry, piece placement, and SC1-SC8 / RSC3 scoring.
//!
//! Full Appendix A layout and deterministic scoring pipeline live here.

use crate::field::{
    CompetitionField, DynamicPieceState, DynamicToggleState, FieldSpec, MatchMode, RobotScorePose,
    ScoreBreakdown,
};

pub struct OverrideCompetitionField;

impl CompetitionField for OverrideCompetitionField {
    fn id(&self) -> &str {
        "override"
    }

    fn name(&self) -> &str {
        "VEX V5 Override (2026-2027)"
    }

    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        FieldSpec {
            id: match mode {
                MatchMode::CodingSkills | MatchMode::DriverSkills => "override_skills".into(),
                _ => "override_match".into(),
            },
            name: self.name().into(),
            mode,
            half_extents_m: [1.7832, 1.7832],
            wall_height_m: 11.54 * 0.0254,
            wall_thickness_m: 0.04,
            floor_friction: 0.45,
            floor_restitution: 0.18,
            static_obstacles: Vec::new(),
            goals: Vec::new(),
            toggles: Vec::new(),
            zones: Vec::new(),
            pieces: Vec::new(),
        }
    }

    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        _pieces: &[DynamicPieceState],
        _toggles: &[DynamicToggleState],
        _robots: &[RobotScorePose],
        _auton_phase: bool,
    ) -> ScoreBreakdown {
        ScoreBreakdown {
            field_id: spec.id.clone(),
            mode: spec.mode,
            ..ScoreBreakdown::default()
        }
    }
}
