//! Robot projects select a single game. Runs can use its competition layouts or the bare perimeter.
use serde::{Deserialize, Serialize};

use super::*;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProjectGame {
    #[default]
    Override,
}
impl ProjectGame {
    pub(super) const SUPPORTED: &[Self] = &[Self::Override];

    pub fn read(root: &std::path::Path) -> Result<Self, String> {
        #[derive(Deserialize)]
        struct Metadata {
            #[serde(default)]
            game: ProjectGame,
        }
        match std::fs::File::open(root.join("ozton.json")) {
            Ok(file) => serde_json::from_reader::<_, Metadata>(file)
                .map(|m| m.game)
                .map_err(|e| format!("ozton.json: {e}")),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Self::default()),
            Err(e) => Err(e.to_string()),
        }
    }
    pub fn phase_durations(
        self,
        format: crate::games::MatchFormat,
    ) -> crate::games::PhaseDurations {
        use crate::games::GameRules;
        match self {
            Self::Override => crate::override_game::rules::Rules.phase_durations(format),
        }
    }

    pub fn inspect_robot(
        self,
        robot: &impl crate::simulation::field::judging::RobotModel,
    ) -> Vec<crate::simulation::field::judging::Finding> {
        match self {
            Self::Override => override_game::inspection::inspect(robot.inspection()),
        }
    }

    pub fn half_extents_m(self) -> [f64; 2] {
        match self {
            Self::Override => override_game::HALF_EXTENTS_M,
        }
    }
    pub fn layouts(self) -> &'static [Layout] {
        match self {
            Self::Override => override_game::LAYOUTS,
        }
    }
    pub fn for_route(self, route: &str) -> &'static Layout {
        match self {
            Self::Override => override_game::for_route(route),
        }
    }
    pub fn layout(self, id: &str) -> Result<&'static Layout, String> {
        self.layouts()
            .iter()
            .find(|l| l.id == id || l.aliases.contains(&id))
            .ok_or_else(|| format!("Field {id:?} does not belong to {self:?}."))
    }
    pub fn resolve(
        self,
        route: &str,
        requested: Option<&str>,
        start: Option<&str>,
    ) -> Result<&'static Layout, String> {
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
fn project_rejects_field_substitution() -> Result<(), String> {
    let g = ProjectGame::Override;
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
