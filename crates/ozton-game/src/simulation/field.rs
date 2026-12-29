//! Extensible competition field and scoring definitions.
//!
//! Each game implements [`CompetitionField`]
//! or loads a declarative [`FieldSpec`] JSON/YAML file.

use std::{fs, path::Path};

use ozton_rigid_body::ColliderShape;
use serde::{Deserialize, Serialize};
pub mod fixtures;
pub mod judging;
mod marks;
mod record;
pub use record::{ScoreRecord, ScoreVersion};
mod projection;
pub mod setup;
pub use judging::RobotScorePose;

pub use crate::{Alliance, simulation::games::wire::*};

/// Borrowed inputs for a single score evaluation.
pub struct Snapshot<'a> {
    pub field: &'a FieldSpec,
    pub pieces: &'a [DynamicPieceState],
    pub toggles: &'a [DynamicToggleState],
    pub robots: &'a [RobotScorePose],
    pub auton_phase: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MatchMode {
    #[default]
    HeadToHead,
    DriverSkills,
    CodingSkills,
    Practice,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct StaticObstacleSpec {
    pub id: String,
    pub pos_m: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub shape: ObstacleShape,
    #[serde(default)]
    pub material: crate::simulation::ContactMaterial,
    pub restitution: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum ObstacleShape {
    Primitive(ColliderShape),
    Mesh { mesh: ObstacleMesh },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum ObstacleMesh {
    LoaderBody,
    LoaderRail,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ZoneSpec {
    pub id: String,
    pub name: String,
    /// Convex 2D polygon vertices `(x_m, y_m)` in field frame.
    pub polygon_xy_m: Vec<[f64; 2]>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct FieldSpec {
    pub id: String,
    pub name: String,
    pub mode: MatchMode,
    /// Square/rectangular field half-extents `[half_x_m, half_y_m]` (VEX portable: 1.7832 m).
    pub half_extents_m: [f64; 2],
    pub wall_height_m: f64,
    pub wall_thickness_m: f64,
    #[serde(default = "default_floor_material")]
    pub floor_material: crate::simulation::ContactMaterial,
    #[serde(default = "default_wall_material")]
    pub wall_material: crate::simulation::ContactMaterial,
    pub floor_restitution: f64,
    pub static_obstacles: Vec<StaticObstacleSpec>,
    pub goals: Vec<GoalSpec>,
    pub toggles: Vec<ToggleSpec>,
    pub zones: Vec<ZoneSpec>,
    pub pieces: Vec<GamePieceSpec>,
}

fn default_floor_material() -> crate::simulation::ContactMaterial {
    crate::simulation::surfaces::FLOOR
}

fn default_wall_material() -> crate::simulation::ContactMaterial {
    crate::simulation::surfaces::WALL
}

/// Layout factory and optional per-simulation rules.
pub trait CompetitionField: Send + Sync {
    fn default_alliance(&self, _mode: MatchMode) -> Alliance {
        Alliance::default()
    }
    fn referee(&self) -> Option<Box<dyn judging::Referee>> {
        None
    }
    fn components(&self) -> Option<&setup::FieldComponents> {
        None
    }
    /// Whether the layout describes preplaced pieces that should settle under
    /// gravity before the robot and match clock start.
    fn starts_at_rest(&self) -> bool {
        false
    }
    fn id(&self) -> &str;
    fn name(&self) -> &str;
    fn build_spec(&self, mode: MatchMode) -> FieldSpec;
    fn evaluate_score(
        &self,
        _spec: &FieldSpec,
        _pieces: &[DynamicPieceState],
        _toggles: &[DynamicToggleState],
        _robots: &[RobotScorePose],
        _auton_phase: bool,
    ) -> Option<ScoreRecord> {
        None
    }
}

/// Registry of available competition field definitions.
pub struct FieldRegistry;

impl FieldRegistry {
    pub fn list_ids() -> &'static [&'static str] {
        crate::simulation::games::ids()
    }

    pub fn builtin(id: &str) -> Option<&'static crate::simulation::games::Layout> {
        crate::simulation::games::layouts().find(|l| {
            l.id.eq_ignore_ascii_case(id.trim())
                || l.aliases.iter().any(|a| a.eq_ignore_ascii_case(id.trim()))
        })
    }

    pub fn resolve(
        id_or_path: &str,
    ) -> Result<(Box<dyn CompetitionField>, FieldSpec), crate::simulation::GameError> {
        if let Some(layout) = Self::builtin(id_or_path) {
            let field = (layout.create)();
            let spec = field.build_spec(layout.mode);
            return Ok((field, spec));
        }
        let path = Path::new(id_or_path);
        if path.is_file() {
            let text = fs::read_to_string(path)
                .map_err(|e| format!("failed to read field spec {}: {e}", path.display()))?;
            let value: serde_json::Value = if path
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("yaml") || e.eq_ignore_ascii_case("yml"))
            {
                serde_yaml_ng::from_str(&text)
                    .map_err(|e| format!("invalid YAML field spec: {e}"))?
            } else {
                serde_json::from_str(&text).map_err(|e| format!("invalid JSON field spec: {e}"))?
            };
            if value.get("layout").is_some() {
                return serde_json::from_value::<setup::Setup>(value)
                    .map_err(|e| format!("invalid field setup: {e}"))?
                    .resolve();
            }
            let spec: FieldSpec =
                serde_json::from_value(value).map_err(|e| format!("invalid field spec: {e}"))?;
            Ok((
                Box::new(crate::simulation::games::CustomField::new(spec.clone())),
                spec,
            ))
        } else {
            Err(format!(
                "unknown field layout '{id_or_path}'; built-in options: {:?}",
                Self::list_ids()
            )
            .into())
        }
    }
}
