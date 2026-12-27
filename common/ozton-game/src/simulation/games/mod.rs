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
