//! Built-in and custom competition field implementations.

use crate::catalog::field;
pub use crate::override_game::simulation as override_game;
mod controls;
mod project;
#[cfg(feature = "scene")]
pub mod scene;
pub use controls::*;
pub use override_game::wire;
pub use project::*;

use crate::simulation::field::{CompetitionField, FieldSpec, MatchMode};

/// A selectable layout. Aliases also resolve recordings and old projects.
pub struct Layout {
    pub id: &'static str,
    pub label: &'static str,
    pub aliases: &'static [&'static str],
    pub mode: MatchMode,
    pub create: fn() -> Box<dyn CompetitionField>,
}

pub(crate) const PERIMETER: Layout = Layout {
    id: "empty",
    label: "Perimeter only",
    aliases: &["calibration_arena", "practice"],
    mode: MatchMode::Practice,
    create: || Box::new(EmptyField),
};

pub fn layouts() -> impl Iterator<Item = &'static Layout> {
    GAMES.iter().flat_map(|game| game.layouts())
}

pub fn ids() -> &'static [&'static str] {
    static IDS: std::sync::LazyLock<Vec<&str>> = std::sync::LazyLock::new(|| {
        let mut seen = std::collections::HashSet::new();
        layouts()
            .map(|l| l.id)
            .filter(|id| seen.insert(*id))
            .collect()
    });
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
            half_extents_m: [crate::portable::HALF_SPAN.value; 2],
            wall_height_m: crate::portable::WALL_HEIGHT.value,
            wall_thickness_m: crate::portable::WALL_THICKNESS.value,
            floor_material: crate::simulation::surfaces::FLOOR,
            wall_material: crate::simulation::surfaces::WALL,
            floor_restitution: field::EMPTY_FLOOR_RESTITUTION,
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

    #[test]
    fn override_uses_firmware_contact_bounds_and_goal_centers() {
        use crate::override_game::OverrideField;

        for (mode, layout) in [
            (MatchMode::HeadToHead, OverrideField::MATCH_PORTABLE),
            (MatchMode::CodingSkills, OverrideField::SKILLS_PORTABLE),
        ] {
            let spec = override_game::OverrideCompetitionField.build_spec(mode);
            assert_eq!(
                Some(spec.half_extents_m),
                layout
                    .contact_bounds()
                    .map(|bounds| bounds.half_extents().to_array())
            );
            for (goal, shared) in spec.goals.iter().zip(layout.goals()) {
                assert_eq!(goal.id, shared.id.as_str());
                assert_eq!(goal.center_m, shared.center.to_array());
            }
        }
    }
}
