//! Built-in and custom competition field implementations.

use crate::catalog::field;
pub use crate::override_game::simulation as override_game;
mod controls {
    //! Host-provided widgets for live actions and behavior item editors.
    use std::ops::RangeInclusive;

    use serde_json::Value;

    use crate::simulation::field::{Alliance, GamePieceSpec, ScoreRecord};

    #[derive(Default)]
    pub struct ScorePanel {
        pub rows: Vec<(&'static str, String)>,
        pub badges: Vec<(String, Option<Alliance>)>,
    }
    /// A live command at a field-space point in metres (right, forward, up).
    pub struct FieldControl {
        pub id: &'static str,
        pub point_m: [f64; 3],
        pub label: String,
        pub readout: Option<String>,
        pub hint: String,
        pub payload: String,
    }

    pub struct Preview {
        pub pieces: Vec<GamePieceSpec>,
        pub score: ScoreRecord,
        pub clip_m: f32,
    }
    pub struct ItemNode {
        pub label: &'static str,
        pub adjustments: &'static [&'static str],
        pub west_side: fn(&str, &str, Option<&str>) -> bool,
        pub default_item: fn(bool) -> Value,
        /// Field zone and game item for a one-shot driver behavior.
        pub starter: fn(bool) -> (&'static str, Value),
        pub adjust: fn(&mut Value, &str),
        pub describe: fn(&Value) -> String,
        pub edit: fn(&mut dyn GameUi, &mut Value),
        pub validate: fn(&Value) -> Result<(), crate::simulation::GameError>,
        pub preview: fn(&Value, bool, f64) -> Option<Preview>,
    }
    pub trait GameUi {
        fn row(&mut self, body: &mut dyn FnMut(&mut dyn GameUi));
        fn scope(&mut self, key: &str, body: &mut dyn FnMut(&mut dyn GameUi));
        fn stack(&mut self, body: &mut dyn FnMut(&mut dyn GameUi));
        fn section(&mut self, title: &str, open: bool, body: &mut dyn FnMut(&mut dyn GameUi));
        fn label(&mut self, text: &str);
        fn weak(&mut self, text: &str);
        fn strong(&mut self, text: &str);
        fn error(&mut self, text: &str);
        fn toggle(&mut self, v: &mut bool, label: &str) -> bool;
        fn action(&mut self, enabled: bool, active: bool, label: &str) -> bool;
        fn number(&mut self, v: &mut f64, range: Option<RangeInclusive<f64>>, unit: &str);
        fn quantity(&mut self, v: &mut u8, range: Option<RangeInclusive<u8>>, unit: &str);
    }
    impl dyn GameUi + '_ {
        pub fn choice<T: PartialEq>(&mut self, current: &mut T, value: T, label: impl AsRef<str>) {
            if self.action(true, *current == value, label.as_ref()) {
                *current = value;
            }
        }
    }
}
mod project;
#[cfg(feature = "scene")]
pub mod scene {
    //! Rendering data in glTF coordinates (+X right, +Y up, -Z forward), metres.
    use glam::{Mat4, Vec3};

    use crate::simulation::field::{GamePieceSpec, MatchMode, ScoreRecord};
    pub struct Placement {
        pub root: &'static str,
        pub transform: Mat4,
        pub finish: Option<&'static str>,
        pub tag: Option<[u16; 9]>,
    }

    pub struct Variant {
        pub kind_code: u8,
        pub variant: u8,
        pub parts: Vec<(&'static str, &'static str)>,
    }
    pub struct Moving {
        pub part: Placement,
        pub key: String,
    }
    pub struct Sectors {
        pub material: &'static str,
        pub faces: Vec<(Vec3, &'static str)>,
    }
    pub trait Scene: Sync + Send {
        fn base_model(&self) -> (&'static str, &'static [u8]);
        fn fixture_model(&self) -> (&'static str, &'static [u8]);
        fn finish_id<'a>(&self, original: &'a str, tint: Option<&'a str>) -> &'a str;
        fn perimeter_transform(&self, width: f32, length: f32) -> Mat4;
        fn base(&self, width: f32, length: f32) -> Vec<Placement>;
        fn fixtures(&self) -> Result<(Vec<Placement>, Vec<Moving>), crate::simulation::GameError>;
        fn transforms(&self, parts: &[Moving], score: Option<&ScoreRecord>) -> Vec<Mat4>;
        fn sectors(&self, _root: &str) -> Option<Sectors> {
            None
        }
        fn variants(&self) -> Vec<Variant>;
        fn initial(&self, mode: MatchMode) -> Vec<GamePieceSpec>;
    }
}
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
