//! Per-world game rules. Only the simulator owns bodies and advances time.
use super::*;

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
    pub moving: bool,
    pub contacts: Vec<(Contact, [f64; 3])>,
}

impl RobotScorePose {
    pub fn in_zone(&self, id: &str) -> bool {
        self.projections.iter().any(|z| z.id.as_ref() == id)
    }
}

#[derive(Clone, Debug)]
pub struct Projection {
    pub id: std::sync::Arc<str>,
    pub point_m: [f64; 3],
    pub(crate) pose: rapier3d_f64::math::Pose,
    pub(crate) shape: rapier3d_f64::prelude::SharedShape,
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
    fn observe(&mut self, frame: &Frame<'_>);
    fn adjudicate(&self, frame: &Frame<'_>, score: &mut ScoreBreakdown);
    fn slides(&self, _field: &FieldSpec) -> Vec<SlideSpec> {
        Vec::new()
    }
    fn slide_target(&self, _index: usize) -> f64 {
        0.
    }
    fn action(&mut self, _id: &str, _frame: &Frame<'_>) -> Result<Option<Release>, String> {
        Err("Unknown field action".into())
    }
    /// One synchronous behavior action. A blocked release must never outlive its gate.
    fn behavior(
        &mut self,
        _item: &serde_json::Value,
        _velocity: Option<[f64; 3]>,
        _stress: bool,
        _frame: &Frame<'_>,
    ) -> Result<Release, String> {
        Err("This game has no behavior actions".into())
    }
    fn pending(&self, _frame: &Frame<'_>) -> Option<Release> {
        None
    }
    fn released(&mut self, _release: &Release, _time: f64, _result: Result<(), &str>) {}
}

/// A force-limited vertical carriage, built from a group of obstacle colliders.
pub struct SlideSpec {
    pub parts: Vec<usize>,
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
