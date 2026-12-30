//! Per-world game rules. Only the simulator owns bodies and advances time.
use super::*;

/// Static measurements from a robot model, before applying any competition limits.
pub struct Inspection {
    pub bounds: Option<Envelope>,
    pub total_w: f64,
    pub drive_w: f64,
    pub raised_w: f64,
    pub incomplete: bool,
}

pub trait RobotModel {
    fn inspection(&self) -> Inspection;
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    #[default]
    Disabled,
    Autonomous,
    Driver,
}

#[derive(Clone, Debug, Default)]
pub struct RobotScorePose {
    pub alliance: Alliance,
    pub touching_perimeter: bool,
    /// Intersections of the actual robot solids with vertical zone prisms.
    pub projections: Vec<Projection>,
    /// Width, length and height in a level frame aligned to chassis yaw.
    pub size_m: Option<[f64; 3]>,
    pub bounds: Option<Envelope>,
    /// Peak speed across all rigid links over the latest integrated step.
    pub max_speed_mps: f64,
    pub max_angular_speed_radps: f64,
    pub contacts: Vec<(Contact, [f64; 3])>,
}

impl RobotScorePose {
    pub fn in_zone(&self, id: &str) -> bool {
        self.projections.iter().any(|z| z.id.as_ref() == id)
    }
}

pub use super::marks::{Envelope, Mark, Projection, Sizing};

#[derive(Clone, Copy, Debug)]
pub enum Contact {
    Floor([f64; 2]),
    Wall([f64; 2]),
    Goal(usize),
    Piece(usize),
    Toggle(usize),
    Obstacle(usize),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Decision {
    Info,
    Pass,
    Fail,
    Violation,
    Review,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Finding {
    pub rule: String,
    pub decision: Decision,
    pub message: String,
    pub time_s: f64,
    pub phase: Phase,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mark: Option<Mark>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Action {
    pub id: String,
    pub label: String,
    pub remaining: u8,
}

#[derive(Default, Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Report {
    pub manual: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub score_detail: Option<String>,
    pub findings: Vec<Finding>,
    pub actions: Vec<Action>,
    pub zones: Vec<String>,
    pub last_action: Option<String>,
    pub provisional: bool,
}

pub struct Frame<'a> {
    pub field: &'a FieldSpec,
    pub pieces: &'a [DynamicPieceState],
    pub toggles: &'a [DynamicToggleState],
    pub robot: &'a RobotScorePose,
    pub time_s: f64,
    pub phase: Phase,
    pub remaining_ms: Option<u64>,
    pub slide_m: &'a [f64],
}

/// Older simulator recordings mixed robot inspection rows into their game report.
pub fn is_inspection_rule(rule: &str) -> bool {
    rule.strip_prefix('R').is_some_and(|number| {
        !number.is_empty() && number.bytes().all(|byte| byte.is_ascii_digit())
    })
}

/// A new instance is created on every field reset. Decisions persist between
/// telemetry packets. An action is committed only after a clear spawn check.
pub trait Referee: Send + Sync {
    fn observe_frame(&mut self, frame: &Frame<'_>);
    fn score_frame(&self, frame: &Frame<'_>) -> ScoreRecord;
    fn slides(&self, _field: &FieldSpec) -> Vec<SlideSpec> {
        Vec::new()
    }
    fn slide_target(&self, _index: usize) -> f64 {
        0.
    }
    fn action(
        &mut self,
        _id: &str,
        _frame: &Frame<'_>,
    ) -> Result<Option<Release>, crate::simulation::GameError> {
        Err("Unknown field action".into())
    }
    /// One synchronous behavior action. A blocked release must never outlive its gate.
    fn behavior(
        &mut self,
        _item: &serde_json::Value,
        _velocity: Option<[f64; 3]>,
        _frame: &Frame<'_>,
    ) -> Result<Release, crate::simulation::GameError> {
        Err("This game has no behavior actions".into())
    }
    fn pending(&self, _frame: &Frame<'_>) -> Option<Release> {
        None
    }
    fn released(
        &mut self,
        _release: &Release,
        _time: f64,
        _result: Result<(), &dyn std::error::Error>,
    ) {
    }
}

/// A force-limited vertical carriage, built from a group of obstacle colliders.
pub struct SlideSpec {
    pub parts: Vec<usize>,
    /// Fixed guide that the prismatic joint models explicitly.
    pub guide: Option<usize>,
    pub travel_m: f64,
    pub mass_kg: f64,
    pub max_force_n: f64,
    pub response_rad_s: f64,
}

/// A group released together. The game supplies a non-interpenetrating arrangement.
pub struct Release {
    pub source: usize,
    pub pieces: Vec<GamePieceSpec>,
    pub velocity_mps: [f64; 3],
}
