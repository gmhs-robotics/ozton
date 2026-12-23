//! Built-in and custom competition field implementations.

pub mod override_game;

use crate::field::{
    CompetitionField, DynamicPieceState, DynamicToggleState, FieldSpec, MatchMode, RobotScorePose,
    ScoreBreakdown,
};

/// Empty standard 12x12 ft VEX field perimeter for driver practice or physical calibration.
pub struct EmptyField;

impl CompetitionField for EmptyField {
    fn id(&self) -> &str {
        "empty"
    }

    fn name(&self) -> &str {
        "Empty VEX V5 Field (12x12 ft)"
    }

    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        FieldSpec {
            id: "empty".into(),
            name: self.name().into(),
            mode,
            half_extents_m: [1.7832, 1.7832],
            wall_height_m: 11.54 * 0.0254,
            wall_thickness_m: 0.04,
            floor_material: crate::ContactMaterial::EvaFoam,
            wall_material: crate::ContactMaterial::FieldPlastic,
            floor_restitution: 0.15,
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

/// Declarative JSON/YAML custom competition field.
pub struct CustomField {
    spec: FieldSpec,
}

impl CustomField {
    pub fn new(spec: FieldSpec) -> Self {
        Self { spec }
    }
}

impl CompetitionField for CustomField {
    fn id(&self) -> &str {
        &self.spec.id
    }

    fn name(&self) -> &str {
        &self.spec.name
    }

    fn build_spec(&self, _mode: MatchMode) -> FieldSpec {
        self.spec.clone()
    }

    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        pieces: &[DynamicPieceState],
        _toggles: &[DynamicToggleState],
        _robots: &[RobotScorePose],
        _auton_phase: bool,
    ) -> ScoreBreakdown {
        let placed_pins = pieces
            .iter()
            .filter(|p| p.active && p.moved)
            .count() as u32;
        ScoreBreakdown {
            field_id: spec.id.clone(),
            mode: spec.mode,
            placed_pins,
            ..ScoreBreakdown::default()
        }
    }
}
