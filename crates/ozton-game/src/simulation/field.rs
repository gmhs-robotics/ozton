//! Extensible competition field and scoring definitions.
//!
//! Each game implements [`CompetitionField`]
//! or loads a declarative [`FieldSpec`] JSON/YAML file.

use std::{fs, path::Path};

use ozton_rigid_body::ColliderShape;
use serde::{Deserialize, Serialize};
pub mod fixtures;
pub mod judging;
mod marks {
    //! Solver witnesses and display geometry attached to referee findings.
    use super::*;
    #[derive(Clone, Debug)]
    pub struct Projection {
        pub id: std::sync::Arc<str>,
        pub point_m: [f64; 3],
        pub pose: rapier3d_f64::math::Pose,
        pub shape: rapier3d_f64::prelude::SharedShape,
    }

    /// Solver witness and, for a projection, the clipped plan view in metres.
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    pub struct Mark {
        pub point_m: [f64; 3],
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        pub outline: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        pub boundary: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pub sizing: Option<Sizing>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pub label: Option<String>,
    }

    /// A level, yaw-oriented box with its origin at the center of its base.
    #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
    pub struct Envelope {
        pub base_m: [f64; 3],
        pub span_m: [f64; 3],
        pub yaw_rad: f64,
    }

    impl Envelope {
        pub fn top(self) -> [f64; 3] {
            let [x, y, z] = self.base_m;
            [x, y, z + self.span_m[2]]
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
    pub struct Sizing {
        pub measured: Envelope,
        pub limit_m: [f64; 3],
    }

    impl Mark {
        pub fn contact(point_m: [f64; 3]) -> Self {
            Self {
                point_m,
                outline: Vec::new(),
                boundary: Vec::new(),
                sizing: None,
                label: None,
            }
        }

        pub fn labeled(mut self, label: impl Into<String>) -> Self {
            self.label = Some(label.into());
            self
        }

        pub fn with_boundary(mut self, boundary: Vec<[f64; 2]>) -> Self {
            self.boundary = boundary;
            self
        }

        pub fn sizing(measured: Envelope, limit_m: [f64; 3]) -> Self {
            let [x, y, z] = measured.base_m;
            let top = [x, y, z + measured.span_m[2].max(limit_m[2])];
            let mut mark = Self::contact(top);
            mark.sizing = Some(Sizing { measured, limit_m });
            mark
        }
    }
}
mod record {
    //! Stable recording envelope. Unknown games still have readable totals and reports.
    use judging::Report;

    use super::*;

    #[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
    pub enum ScoreVersion {
        #[default]
        #[serde(rename = "1")]
        V1,
    }

    #[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
    pub struct ScoreRecord {
        pub version: ScoreVersion,
        pub game_id: String,
        #[serde(default)]
        pub referee: Report,
        pub field_id: String,
        pub mode: MatchMode,
        pub red_score: i32,
        pub blue_score: i32,
        pub skills_score: i32,
        pub red_auton_bonus: i32,
        pub blue_auton_bonus: i32,
        pub red_awp: bool,
        pub blue_awp: bool,
        pub state: serde_json::Value,
    }
    impl ScoreRecord {
        pub fn decode(bytes: &[u8]) -> Option<Self> {
            let json: serde_json::Value = serde_json::from_slice(bytes).ok()?;
            if ["version", "game_id", "state"]
                .iter()
                .any(|key| json.get(key).is_some())
            {
                serde_json::from_value(json).ok()
            } else {
                // Only the original format predates game IDs.
                serde_json::from_value::<ScoreBreakdown>(json)
                    .ok()
                    .map(Into::into)
            }
        }
        pub fn points_for_route(&self, route: &str) -> i32 {
            let route = route.to_ascii_lowercase();
            if matches!(self.mode, MatchMode::DriverSkills | MatchMode::CodingSkills) {
                self.skills_score
            } else if route.contains("red") {
                self.red_score
            } else if route.contains("blue") {
                self.blue_score
            } else {
                self.red_score.max(self.blue_score).max(self.skills_score)
            }
        }
        pub fn referee_score_detail(&self) -> Option<&str> {
            self.referee.score_detail.as_deref()
        }
    }
}
pub use record::{ScoreRecord, ScoreVersion};
mod projection {
    //! Display geometry is computed only when a ruling is recorded. It never
    //! determines a violation. The narrow phase tests the original solid.
    use std::f64::consts::TAU;

    use rapier3d_f64::math::Vector;

    use crate::simulation::field::{
        FieldSpec,
        judging::{Mark, Projection},
    };

    impl Projection {
        pub fn mark(&self, field: &FieldSpec) -> Mark {
            let mut mark = Mark::contact(self.point_m);
            let Some(zone) = field.zones.iter().find(|z| z.id == self.id.as_ref()) else {
                return mark;
            };
            mark.boundary = zone.polygon_xy_m.clone();
            if let Some(first) = mark.boundary.first().copied() {
                mark.boundary.push(first);
            }
            let Some(shape) = self.shape.as_support_map() else {
                return mark;
            };
            // Ordered support points trace a convex silhouette, including tilted
            // wheels and rotated arms. Round surfaces are tessellated for display.
            for i in 0..48 {
                let (s, c) = (TAU * (f64::from(i) + 0.5) / 48.).sin_cos();
                let p = shape.support_point(&self.pose, Vector::new(c, s, 0.));
                mark.outline.push([p.x, p.y]);
            }
            mark.outline.dedup();
            let polygon = &zone.polygon_xy_m;
            let edges = polygon.iter().zip(polygon.iter().cycle().skip(1));
            let winding = edges
                .clone()
                .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
                .sum::<f64>()
                .signum();
            // Sutherland-Hodgman clipping against either polygon winding.
            for (a, b) in edges {
                let distance = |[x, y]: [f64; 2]| {
                    winding * ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]))
                };
                let old = std::mem::take(&mut mark.outline);
                let Some(mut prev) = old.last().copied() else {
                    break;
                };
                for next in old {
                    let (u, v) = (distance(prev), distance(next));
                    if (u >= 0.) != (v >= 0.) {
                        mark.outline.push(std::array::from_fn(|i| {
                            prev[i] + (next[i] - prev[i]) * u / (u - v)
                        }));
                    }
                    if v >= 0. {
                        mark.outline.push(next);
                    }
                    prev = next;
                }
            }
            mark
        }
    }
}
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
    /// Resolve a named starting piece with game-owned shape, mass and finishes.
    fn preload(&self, _item: &str) -> Option<GamePieceSpec> {
        None
    }
    fn default_alliance(&self, _mode: MatchMode) -> Alliance {
        Alliance::default()
    }
    fn referee(&self) -> Option<Box<dyn judging::Referee>> {
        None
    }
    fn components(&self) -> Option<&setup::FieldComponents> {
        None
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
