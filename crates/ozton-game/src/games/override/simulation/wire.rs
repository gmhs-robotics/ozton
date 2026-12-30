//! Original layout and recording schema. Keep historical JSON field and variant names.
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::simulation::field::{Alliance, MatchMode, judging::Report};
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

/// Live state of a field toggle element.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DynamicToggleState {
    pub id: String,
    pub quadrant: String,
    pub state: ToggleState,
    pub angle_rad: f64,
    #[serde(default)]
    pub angular_speed_radps: f64,
    /// World-frame offset from the seated axle position.
    #[serde(default)]
    pub axle_offset_m: [f64; 3],
    #[serde(default)]
    pub axle_speed_mps: f64,
    pub touched_by_robot: bool,
}

/// Deterministic match or skills score breakdown.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct ScoreBreakdown {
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
    #[serde(flatten)]
    pub details: Details,
}
impl std::ops::Deref for ScoreBreakdown {
    type Target = Details;
    fn deref(&self) -> &Details {
        &self.details
    }
}
impl std::ops::DerefMut for ScoreBreakdown {
    fn deref_mut(&mut self) -> &mut Details {
        &mut self.details
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Details {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loaders: Option<super::loaders::Status>,
    pub red_scored_halves: u32,
    pub blue_scored_halves: u32,
    pub red_yellow_halves: u32,
    pub blue_yellow_halves: u32,
    pub red_midfield_robots: u32,
    pub blue_midfield_robots: u32,
    pub placed_pins: u32,
    pub placed_cups: u32,
    #[serde(default)]
    pub toggle_offsets_m: BTreeMap<String, [f64; 3]>,
    #[serde(default)]
    pub toggle_angles_rad: BTreeMap<String, f64>,
    pub toggle_states: BTreeMap<String, ToggleState>,
}

use crate::simulation::{field::ScoreRecord, games::Season};
impl From<ScoreBreakdown> for ScoreRecord {
    fn from(mut s: ScoreBreakdown) -> Self {
        if s.referee.score_detail.is_none() {
            s.referee.score_detail = s.referee_score_detail().map(|v| v.into_owned());
        }
        Self {
            version: Default::default(),
            game_id: super::OverrideCompetitionField.id().into(),
            state: serde_json::json!(s.details),
            referee: s.referee,
            field_id: s.field_id,
            mode: s.mode,
            red_score: s.red_score,
            blue_score: s.blue_score,
            skills_score: s.skills_score,
            red_auton_bonus: s.red_auton_bonus,
            blue_auton_bonus: s.blue_auton_bonus,
            red_awp: s.red_awp,
            blue_awp: s.blue_awp,
        }
    }
}
impl ScoreBreakdown {
    pub(crate) fn override_score_detail(&self) -> String {
        format!(
            "{} placed pins · {} placed cups",
            self.placed_pins, self.placed_cups
        )
    }

    /// Display text for the shared referee panel, including older Override recordings.
    pub fn referee_score_detail(&self) -> Option<std::borrow::Cow<'_, str>> {
        if let Some(detail) = &self.referee.score_detail {
            Some(std::borrow::Cow::Borrowed(detail))
        } else if self.referee.manual.starts_with("V5RC Override") {
            Some(std::borrow::Cow::Owned(self.override_score_detail()))
        } else {
            None
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct GamePieceSpec {
    /// Explicit geometry for custom pieces. Old recordings use the kind's default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<crate::simulation::ColliderShape>,
    pub id: String,
    pub kind: GamePieceKind,
    /// Index into the game’s material table.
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

/// Live dynamic state of one game piece in the simulation.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DynamicPieceState {
    pub id: usize,
    /// Assigned to the robot before the first disabled step.
    #[serde(default)]
    pub is_preload: bool,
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

impl crate::simulation::GamePieceSpec {
    pub fn state(&self, id: usize) -> DynamicPieceState {
        let p = self;
        DynamicPieceState {
            id,
            is_preload: false,
            kind: p.kind.clone(),
            variant: p.variant,
            active: true,
            static_body: p.static_body,
            moved: false,
            pos_m: p.pos_m,
            quat_xyzw: p.quat_xyzw,
            vel_mps: [0.0; 3],
            angvel_radps: [0.0; 3],
            radius_m: p.radius_m,
            half_len_m: p.half_len_m,
            pin_halves: p.pin_halves,
            cup_top_opaque: p.cup_top_opaque,
            nested_in: None,
            captured_by: None,
            init_pos_m: p.pos_m,
        }
    }
}
