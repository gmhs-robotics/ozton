//! Built-in and custom competition field implementations.

pub mod override_game;
pub use override_game::wire;

use crate::field::{CompetitionField, FieldSpec, MatchMode};

/// A selectable layout. Aliases also resolve recordings and old projects.
pub struct Layout {
    pub id: &'static str,
    pub label: &'static str,
    pub aliases: &'static [&'static str],
    pub mode: MatchMode,
    pub create: fn() -> Box<dyn CompetitionField>,
}

pub const LAYOUTS: &[Layout] = &[
    override_game::MATCH,
    override_game::SKILLS,
    Layout {
        id: "empty",
        label: "Empty 12x12",
        aliases: &["calibration_arena", "practice"],
        mode: MatchMode::Practice,
        create: || Box::new(EmptyField),
    },
];

pub fn default_layout(skills: bool) -> &'static Layout {
    if skills {
        &override_game::SKILLS
    } else {
        &override_game::MATCH
    }
}

pub fn ids() -> &'static [&'static str] {
    static IDS: std::sync::LazyLock<Vec<&str>> =
        std::sync::LazyLock::new(|| LAYOUTS.iter().map(|l| l.id).collect());
    &IDS
}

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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_override_field_implements_scoring() {
        let empty = EmptyField;
        let empty_spec = empty.build_spec(MatchMode::Practice);
        assert!(
            empty
                .evaluate_score(&empty_spec, &[], &[], &[], false)
                .is_none()
        );

        let custom = CustomField::new(empty_spec.clone());
        assert!(
            custom
                .evaluate_score(&empty_spec, &[], &[], &[], false)
                .is_none()
        );

        let ov = override_game::OverrideCompetitionField;
        let ov_spec = ov.build_spec(MatchMode::HeadToHead);
        assert!(ov.evaluate_score(&ov_spec, &[], &[], &[], false).is_some());
    }
}
