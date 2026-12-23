//! Extensible competition field and scoring definitions.
//!
//! Any VEX V5 game (starting with 2026-2027 Override) implements [`CompetitionField`]
//! or loads a declarative [`FieldSpec`] JSON/YAML file.

use std::{collections::BTreeMap, fs, path::Path};

use serde::{Deserialize, Serialize};

use crate::spec::ColliderShape;
pub mod setup;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Alliance {
    Red,
    #[default]
    Blue,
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

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToggleState {
    #[default]
    Neutral,
    Red,
    Blue,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PinHalfColor {
    Red,
    Blue,
    Yellow,
}

#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GamePieceKind {
    Pin,
    Cup,
    Custom(String),
}

impl GamePieceKind {
    pub fn wire_code(&self) -> u8 {
        match self {
            Self::Pin => 0,
            Self::Cup => 1,
            Self::Custom(_) => 2,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct StaticObstacleSpec {
    pub id: String,
    pub pos_m: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub shape: ColliderShape,
    #[serde(default)]
    pub material: crate::ContactMaterial,
    pub restitution: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct GoalSpec {
    pub id: String,
    pub name: String,
    /// Optional quadrant ownership (`"red_nw"`, `"blue_ne"`, etc.) or `None` for Midfield.
    pub quadrant: Option<String>,
    pub alliance: Option<Alliance>,
    pub center_m: [f64; 2],
    pub riser_m: f64,
    pub top_m: f64,
    pub housing_half_m: f64,
    pub upper_half_m: f64,
    pub opening_radius_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ToggleSpec {
    pub id: String,
    pub quadrant: String,
    pub center_m: [f64; 3],
    pub length_m: f64,
    pub face_width_m: f64,
    pub hinge_axis: [f64; 3],
    pub initial_state: ToggleState,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ZoneSpec {
    pub id: String,
    pub name: String,
    /// Convex 2D polygon vertices `(x_m, y_m)` in field frame.
    pub polygon_xy_m: Vec<[f64; 2]>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct GamePieceSpec {
    pub id: String,
    pub kind: GamePieceKind,
    /// Visual/color variant code (for Override: pins 0=R/Y, 1=B/Y, 2=R/B, 3=Y/Y, 4=goal; cups 0=opaque-up, 1=clear-up).
    pub variant: u8,
    pub static_body: bool,
    pub pos_m: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub mass_kg: f64,
    pub radius_m: f64,
    pub half_len_m: f64,
    /// Optional two-half colors for Pins (`[bottom_half, top_half]` in piece local +Z).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pin_halves: Option<[PinHalfColor; 2]>,
    /// For Cups: whether the +Z half is opaque (`true`) or clear (`false`).
    #[serde(default)]
    pub cup_top_opaque: bool,
    /// Optional index of parent Cup this Pin starts nested inside.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nested_in: Option<usize>,
}

/// Complete declarative field layout specification.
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
    pub floor_material: crate::ContactMaterial,
    #[serde(default = "default_wall_material")]
    pub wall_material: crate::ContactMaterial,
    pub floor_restitution: f64,
    pub static_obstacles: Vec<StaticObstacleSpec>,
    pub goals: Vec<GoalSpec>,
    pub toggles: Vec<ToggleSpec>,
    pub zones: Vec<ZoneSpec>,
    pub pieces: Vec<GamePieceSpec>,
}

fn default_floor_material() -> crate::ContactMaterial {
    crate::ContactMaterial::EvaFoam
}

fn default_wall_material() -> crate::ContactMaterial {
    crate::ContactMaterial::FieldPlastic
}

/// Live dynamic state of one game piece in the simulation.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DynamicPieceState {
    pub id: usize,
    pub kind: GamePieceKind,
    pub variant: u8,
    pub active: bool,
    pub static_body: bool,
    pub moved: bool,
    pub pos_m: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub vel_mps: [f64; 3],
    pub angvel_radps: [f64; 3],
    pub radius_m: f64,
    pub half_len_m: f64,
    pub pin_halves: Option<[PinHalfColor; 2]>,
    pub cup_top_opaque: bool,
    pub nested_in: Option<usize>,
    pub captured_by: Option<String>,
    pub init_pos_m: [f64; 3],
}

/// Live state of a field toggle element.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DynamicToggleState {
    pub id: String,
    pub quadrant: String,
    pub state: ToggleState,
    pub angle_rad: f64,
    pub touched_by_robot: bool,
}

/// Robot end-of-match / live pose summary passed to scoring rules.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct RobotScorePose {
    pub alliance: Alliance,
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub footprint_half_extents_m: [f64; 2],
    pub touching_perimeter: bool,
}

/// Deterministic match or skills score breakdown.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct ScoreBreakdown {
    pub field_id: String,
    pub mode: MatchMode,
    pub red_score: i32,
    pub blue_score: i32,
    pub skills_score: i32,
    pub red_auton_bonus: i32,
    pub blue_auton_bonus: i32,
    pub red_awp: bool,
    pub blue_awp: bool,
    pub red_scored_halves: u32,
    pub blue_scored_halves: u32,
    pub red_yellow_halves: u32,
    pub blue_yellow_halves: u32,
    pub red_midfield_robots: u32,
    pub blue_midfield_robots: u32,
    pub placed_pins: u32,
    pub placed_cups: u32,
    pub toggle_states: BTreeMap<String, ToggleState>,
}

/// Extensible trait for competition games (Override, future VEX V5 games, custom arenas).
pub trait CompetitionField: Send + Sync {
    fn components(&self) -> Option<&setup::FieldComponents> {
        None
    }
    fn id(&self) -> &str;
    fn name(&self) -> &str;
    fn build_spec(&self, mode: MatchMode) -> FieldSpec;
    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        pieces: &[DynamicPieceState],
        toggles: &[DynamicToggleState],
        robots: &[RobotScorePose],
        auton_phase: bool,
    ) -> ScoreBreakdown;
}

/// Registry of available competition field definitions.
pub struct FieldRegistry;

impl FieldRegistry {
    pub fn list_ids() -> &'static [&'static str] {
        &["override_match", "override_skills", "empty"]
    }

    pub fn resolve(id_or_path: &str) -> Result<(Box<dyn CompetitionField>, FieldSpec), String> {
        let lower = id_or_path.trim().to_ascii_lowercase();
        match lower.as_str() {
            "" | "override" | "override_match" | "match" => {
                let field = crate::fields::override_game::OverrideCompetitionField;
                let spec = field.build_spec(MatchMode::HeadToHead);
                Ok((Box::new(field), spec))
            }
            "override_skills" | "skills" => {
                let field = crate::fields::override_game::OverrideCompetitionField;
                let spec = field.build_spec(MatchMode::CodingSkills);
                Ok((Box::new(field), spec))
            }
            // Keep legacy recordings and saved projects readable.
            "empty" | "calibration_arena" | "practice" => {
                let field = crate::fields::EmptyField;
                let spec = field.build_spec(MatchMode::Practice);
                Ok((Box::new(field), spec))
            }
            _ => {
                let path = Path::new(id_or_path);
                if path.is_file() {
                    let text = fs::read_to_string(path).map_err(|e| {
                        format!("failed to read field spec {}: {e}", path.display())
                    })?;
                    let value: serde_json::Value =
                        if path.extension().and_then(|e| e.to_str()).is_some_and(|e| {
                            e.eq_ignore_ascii_case("yaml") || e.eq_ignore_ascii_case("yml")
                        }) {
                            serde_yaml_ng::from_str(&text)
                                .map_err(|e| format!("invalid YAML field spec: {e}"))?
                        } else {
                            serde_json::from_str(&text)
                                .map_err(|e| format!("invalid JSON field spec: {e}"))?
                        };
                    if value.get("layout").is_some() {
                        return serde_json::from_value::<setup::Setup>(value)
                            .map_err(|e| format!("invalid field setup: {e}"))?
                            .resolve();
                    }
                    let spec: FieldSpec = serde_json::from_value(value)
                        .map_err(|e| format!("invalid field spec: {e}"))?;
                    Ok((
                        Box::new(crate::fields::CustomField::new(spec.clone())),
                        spec,
                    ))
                } else {
                    Err(format!(
                        "unknown field layout '{id_or_path}'; built-in options: {:?}",
                        Self::list_ids()
                    ))
                }
            }
        }
    }
}
