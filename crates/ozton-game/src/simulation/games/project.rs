//! Robot projects select a single game. Runs can use its competition layouts or the bare perimeter.
use serde::{Deserialize, Serialize};

use super::*;
use crate::{
    games::{MatchFormat, PhaseDurations},
    simulation::field::judging::{Finding, Inspection, RobotModel},
};

/// Compiled catalog. Projects must select a game by ID.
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
        let raw = std::fs::read_to_string(root.join("Cargo.toml"))?;
        let cargo: toml::Table = toml::from_str(&raw).map_err(|e| format!("Cargo.toml: {e}"))?;
        let game = cargo
            .get("package")
            .and_then(|package| package.get("metadata"))
            .and_then(|metadata| metadata.get("ozton"))
            .and_then(|ozton| ozton.get("game"))
            .and_then(toml::Value::as_str)
            .ok_or("Cargo.toml requires package.metadata.ozton.game")?;
        Ok(Self::find(game).ok_or_else(|| format!("Unknown game {game:?}"))?)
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
