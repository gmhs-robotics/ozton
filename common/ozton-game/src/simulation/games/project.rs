//! Robot projects select a single game. Runs can use its competition layouts or the bare perimeter.
use serde::{Deserialize, Serialize};

use super::*;
use crate::{
    games::{MatchFormat, PhaseDurations},
    simulation::field::judging::{Finding, Inspection, RobotModel},
};

/// Compiled catalog. First entry is the default for projects without a game ID.
pub static GAMES: &[ProjectGame] = &[ProjectGame(&override_game::OverrideCompetitionField)];

pub trait Season: Sync + Send {
    #[cfg(feature = "scene")]
    fn scene(&self) -> &'static dyn scene::Scene;
    fn item_node(&self) -> Option<&'static ItemNode> {
        None
    }
    fn panel(&self, _state: &serde_json::Value) -> ScorePanel {
        ScorePanel::default()
    }
    /// Per-simulator display options. These never change the rules or recorded state.
    fn field_settings(&self, _ui: &mut dyn GameUi, _settings: &mut serde_json::Value) {}
    /// Available commands for the exact score snapshot used to draw the field.
    fn field_controls(
        &self,
        _state: &serde_json::Value,
        _settings: &serde_json::Value,
    ) -> Vec<FieldControl> {
        Vec::new()
    }
    /// Synchronize the inspector selection after the user operates a field control.
    fn select_control(&self, _plan: &mut serde_json::Value, _control: &FieldControl) {}
    fn controls(
        &self,
        _ui: &mut dyn GameUi,
        _plan: &mut serde_json::Value,
        _state: &serde_json::Value,
        _send: &dyn Fn(String),
    ) -> bool {
        false
    }
    /// Points to optimize for a route. Games can supply a different objective.
    fn objective(&self, score: &crate::simulation::field::ScoreRecord, route: &str) -> i32 {
        score.points_for_route(route)
    }
    fn id(&self) -> &'static str;
    fn title(&self) -> &'static str;
    fn layouts(&self) -> &'static [Layout];
    fn for_route(&self, route: &str) -> &'static Layout;
    fn half_extents_m(&self) -> [f64; 2];
    fn phase_durations(&self, format: MatchFormat) -> PhaseDurations;
    fn inspect(&self, robot: Inspection) -> Vec<Finding>;
}

#[derive(Clone, Copy)]
pub struct ProjectGame(&'static dyn Season);
impl std::ops::Deref for ProjectGame {
    type Target = dyn Season;
    fn deref(&self) -> &Self::Target {
        self.0
    }
}
impl Default for ProjectGame {
    fn default() -> Self {
        GAMES[0]
    }
}
impl std::fmt::Debug for ProjectGame {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.title())
    }
}
impl PartialEq for ProjectGame {
    fn eq(&self, other: &Self) -> bool {
        self.id() == other.id()
    }
}
impl Eq for ProjectGame {}
impl Serialize for ProjectGame {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(self.id())
    }
}
impl<'de> Deserialize<'de> for ProjectGame {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let id = String::deserialize(d)?;
        Self::find(&id).ok_or_else(|| serde::de::Error::custom(format!("Unknown game {id:?}")))
    }
}
impl ProjectGame {
    pub fn find(id: &str) -> Option<Self> {
        GAMES.iter().copied().find(|g| g.id() == id)
    }
    pub fn inspect_robot(self, robot: &impl RobotModel) -> Vec<Finding> {
        self.inspect(robot.inspection())
    }
    pub fn read(root: &std::path::Path) -> Result<Self, crate::simulation::GameError> {
        #[derive(Deserialize)]
        struct Metadata {
            #[serde(default)]
            game: ProjectGame,
        }
        match std::fs::File::open(root.join("ozton.json")) {
            Ok(file) => Ok(serde_json::from_reader::<_, Metadata>(file)
                .map(|m| m.game)
                .map_err(|e| format!("ozton.json: {e}"))?),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Self::default()),
            Err(e) => Err(e.into()),
        }
    }
    pub fn layout(self, id: &str) -> Result<&'static Layout, crate::simulation::GameError> {
        Ok(self
            .layouts()
            .iter()
            .find(|l| l.id == id || l.aliases.contains(&id))
            .ok_or_else(|| format!("Field {id:?} does not belong to {self:?}."))?)
    }
    pub fn resolve(
        self,
        route: &str,
        requested: Option<&str>,
        start: Option<&str>,
    ) -> Result<&'static Layout, crate::simulation::GameError> {
        // Older CAD bundles used "empty" for a start without a layout preference.
        let start = start
            .filter(|s| !matches!(*s, "empty" | "practice" | "calibration_arena" | ""))
            .map(|s| self.layout(s))
            .transpose()?;
        if let Some(id) = requested
            .map(str::trim)
            .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("auto"))
        {
            return self.layout(id);
        }
        Ok(start.unwrap_or_else(|| self.for_route(route)))
    }
}
#[test]
fn project_rejects_field_substitution() -> Result<(), crate::simulation::GameError> {
    let g = ProjectGame::default();
    for id in ["arbitrary.yaml", "another-game"] {
        assert!(g.resolve("default", Some(id), None).is_err());
    }
    assert_eq!(g.resolve("Skills", Some("empty"), None)?.id, "empty");
    assert_eq!(
        g.resolve("Skills", None, Some("empty"))?.id,
        override_game::SKILLS.id
    );
    assert!(g.resolve("default", Some("match"), Some("other")).is_err());
    assert!(serde_json::from_str::<ProjectGame>(r#""other""#).is_err());
    Ok(())
}

#[test]
fn registry_ids_are_unambiguous() {
    let mut games = std::collections::HashSet::new();
    let mut fields = std::collections::HashSet::new();
    for &game in GAMES {
        assert!(!game.id().is_empty() && games.insert(game.id()));
        assert_eq!(
            serde_json::from_value::<ProjectGame>(serde_json::json!(game)).unwrap(),
            game
        );
        for layout in game.layouts() {
            assert_eq!(game.layout(layout.id).unwrap().id, layout.id);
            if layout.id != PERIMETER.id {
                assert!(
                    fields.insert(layout.id.to_ascii_lowercase()),
                    "duplicate field {}",
                    layout.id
                );
            }
            assert_eq!(
                crate::simulation::field::FieldRegistry::builtin(layout.id)
                    .unwrap()
                    .id,
                layout.id
            );
        }
    }
}
