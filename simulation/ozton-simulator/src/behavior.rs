//! Host-side behavior graphs. Game payloads belong to the field implementation.
mod groups {
    //! A group imports just the inputs of one named condition. Each use gets its own timers.
    use std::collections::BTreeSet;

    use super::*;

    impl Library {
        pub(super) fn expand(&self, source: &Profile) -> Result<Profile, crate::SimulationError> {
            let mut nodes = Vec::new();
            for n in &source.nodes {
                if n.id.contains('/') || n.inputs.iter().any(|v| v.contains('/')) {
                    return Err("The / separator is reserved for groups".into());
                }
                let Op::Group { profile, output } = &n.op else {
                    nodes.push(n.clone());
                    continue;
                };
                if !n.inputs.is_empty() {
                    return Err(
                        format!("{}: group inputs come from the source profile", n.id).into(),
                    );
                }
                let p = self
                    .profiles
                    .get(profile)
                    .ok_or_else(|| format!("Missing group profile {profile}"))?;
                let mut visited = BTreeSet::new();
                let mut queue = vec![output];
                let scoped = |id: &String| {
                    if id == output {
                        n.id.clone()
                    } else {
                        format!("{}/{id}", n.id)
                    }
                };
                while let Some(id) = queue.pop() {
                    if !visited.insert(id) {
                        continue;
                    }
                    let original = p
                        .nodes
                        .iter()
                        .find(|v| v.id == *id)
                        .ok_or_else(|| format!("Unknown condition {profile}/{id}"))?;
                    if !original.op.group_condition() {
                        return Err(format!(
                            "{profile}/{id}: groups can only include conditions and logic"
                        )
                        .into());
                    }
                    queue.extend(&original.inputs);
                    nodes.push(Node {
                        id: scoped(id),
                        inputs: original.inputs.iter().map(scoped).collect(),
                        xy: n.xy,
                        op: original.op.clone(),
                    });
                    if nodes.len() > 256 {
                        return Err("Expanded profile exceeds 256 nodes".into());
                    }
                }
            }
            Ok(Profile { nodes })
        }
    }
    impl Op {
        pub fn group_condition(&self) -> bool {
            use Op::*;
            matches!(
                self,
                During { .. }
                    | Elapsed { .. }
                    | Region { .. }
                    | Rect { .. }
                    | Near { .. }
                    | Approaching { .. }
                    | Heading { .. }
                    | Stationary { .. }
                    | All
                    | Any
                    | Not
                    | Branch
                    | Edge
                    | Stable { .. }
                    | Cooldown { .. }
                    | Count { .. }
            )
        }
    }
}
mod program;
mod runtime;
mod schedule {
    //! The compiler and editor must agree about the order of independent actions.
    use std::collections::BTreeMap;

    use super::Profile;

    pub(super) struct Step {
        /// Position in the original document.
        pub node: usize,
        /// Positions in the schedule, in socket order.
        pub args: Vec<usize>,
    }

    impl Profile {
        /// Keep document order within each pass. A newly ready node earlier in the
        /// document waits until the next pass, preserving replay and action ordering.
        /// Empty sockets are drafts. Missing links and cycles remain unscheduled.
        pub(super) fn schedule(&self) -> Vec<Step> {
            let mut ready = BTreeMap::new();
            let mut steps = Vec::with_capacity(self.nodes.len());
            loop {
                let before = steps.len();
                for (node, n) in self.nodes.iter().enumerate() {
                    if ready.contains_key(&n.id) {
                        continue;
                    }
                    let Some(args) = n
                        .inputs
                        .iter()
                        .filter(|id| !id.is_empty())
                        .map(|id| ready.get(id).copied())
                        .collect::<Option<Vec<_>>>()
                    else {
                        continue;
                    };
                    ready.insert(&n.id, steps.len());
                    steps.push(Step { node, args });
                }
                if steps.len() == before || steps.len() == self.nodes.len() {
                    return steps;
                }
            }
        }

        /// Columns in document order. Keep short branches next to their first
        /// consumer so their wires don't disappear behind longer branches.
        pub fn layout_columns(&self) -> Vec<usize> {
            let steps = self.schedule();
            let mut depth = vec![0; steps.len()];
            for (i, step) in steps.iter().enumerate() {
                depth[i] = step
                    .args
                    .iter()
                    .map(|&arg| depth[arg] + 1)
                    .max()
                    .unwrap_or(0);
            }
            let mut next = vec![None; steps.len()];
            let mut columns = vec![0; self.nodes.len()];
            for (i, step) in steps.iter().enumerate().rev() {
                let column = next[i].unwrap_or(depth[i]);
                columns[step.node] = column;
                for &arg in &step.args {
                    next[arg] = Some(next[arg].unwrap_or(column - 1).min(column - 1));
                }
            }
            columns
        }
    }
}
mod storage;
fn zero_position(xy: &[f32; 2]) -> bool {
    *xy == [0.; 2]
}
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufRead, BufReader, Write},
    path::{Path, PathBuf},
};

pub use runtime::Runner;
use serde::{Deserialize, Serialize};

use crate::field::judging::Phase;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Library {
    pub version: u32,
    pub profiles: BTreeMap<String, Profile>,
    pub routes: BTreeMap<String, Vec<String>>,
}
impl Default for Library {
    fn default() -> Self {
        Self {
            version: 1,
            profiles: BTreeMap::new(),
            routes: BTreeMap::new(),
        }
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    pub nodes: Vec<Node>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Node {
    pub id: String,
    #[serde(default)]
    pub inputs: Vec<String>,
    #[serde(default, skip_serializing_if = "zero_position")]
    pub xy: [f32; 2],
    pub op: Op,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Op {
    During {
        phase: Phase,
    },
    /// One game-defined assembly, optionally following another item.
    GameItem {
        item: serde_json::Value,
    },
    Group {
        profile: String,
        output: String,
    },
    Elapsed {
        seconds: f64,
    },
    Region {
        zone: String,
        #[serde(default)]
        link: String,
        inside: bool,
    },
    Rect {
        center_m: [f64; 2],
        half_m: [f64; 2],
        #[serde(default)]
        link: String,
        inside: bool,
    },
    Near {
        point_m: [f64; 2],
        radius_m: f64,
    },
    Approaching {
        point_m: [f64; 2],
    },
    Heading {
        degrees: f64,
        tolerance: f64,
    },
    Stationary {
        mps: f64,
        deg_s: f64,
    },
    Contact {
        link: String,
    },
    Capture {
        #[serde(default)]
        link: String,
        center_m: [f64; 3],
        half_m: [f64; 3],
        dwell_s: f64,
    },
    All,
    Any,
    Not,
    Branch,
    Edge,
    Stable {
        seconds: f64,
        #[serde(default)]
        jitter_s: f64,
    },
    Cooldown {
        seconds: f64,
    },
    Count {
        target: u32,
    },
    Sequence {
        items: Vec<serde_json::Value>,
        #[serde(default)]
        order: Order,
        #[serde(default)]
        weights: Vec<f64>,
    },
    Curve {
        points: Vec<Point>,
        #[serde(default)]
        spread_mps: f64,
    },
    Action {
        /// Zero plays the entire connected sequence once.
        #[serde(default)]
        count: u32,
        interval_s: f64,
        timeout_s: f64,
        #[serde(default)]
        per_entry: bool,
    },
    Assert {
        timeout_s: f64,
        message: String,
    },
    Fail {
        message: String,
    },
    Partner {
        axes: [i8; 4],
        buttons: u16,
    },
}
#[derive(Default, Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Order {
    #[default]
    Ordered,
    Shuffle,
    Weighted,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Point {
    pub time_s: f64,
    /// Inward, north and down from release.
    pub offset_m: [f64; 3],
}
/// Least squares fit to ballistic samples, with a fixed release origin.
pub fn fit(points: &[Point]) -> Result<[f64; 3], crate::SimulationError> {
    let mut sum = [0.; 3];
    let mut norm = 0.;
    for p in points {
        let t = p.time_s;
        if !(0.01..=1.).contains(&t) {
            return Err("Use times from 0.01 to 1 s".into());
        }
        let mut delta = p.offset_m;
        delta[2] -= crate::physics::GRAVITY * t * t / 2.;
        for i in 0..3 {
            sum[i] += t * delta[i];
        }
        norm += t * t;
    }
    let velocity = sum.map(|v| v / norm);
    if !velocity.iter().all(|v| v.is_finite())
        || points.windows(2).any(|p| p[0].time_s >= p[1].time_s)
    {
        return Err("Supply increasing, finite curve points".into());
    }
    Ok(velocity)
}
/// Time for a point released from rest to descend this distance.
pub fn fall_time(down_m: f64) -> f64 {
    (2. * down_m / crate::physics::GRAVITY).sqrt()
}
pub fn trajectory(v: [f64; 3], t: f64) -> [f64; 3] {
    [
        v[0] * t,
        v[1] * t,
        v[2] * t + crate::physics::GRAVITY * t * t / 2.,
    ]
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Event {
    pub time_s: f64,
    pub profile: String,
    pub node: String,
    pub kind: String,
    pub detail: String,
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Report {
    pub events: Vec<Event>,
    pub releases: u32,
    pub contacts: u32,
    #[serde(default)]
    pub captures: u32,
    pub failures: Vec<String>,
    pub active: BTreeMap<String, Vec<String>>,
    pub pending: Vec<String>,
}
impl Report {
    pub fn push(&mut self, e: Event) {
        let key = format!("{}/{}", e.profile, e.node);
        match e.kind.as_str() {
            "release" => self.releases += 1,
            "contact" => self.contacts += 1,
            "capture" => self.captures += 1,
            "failure" => {
                self.pending
                    .retain(|k| !k.starts_with(&format!("{}/", e.profile)));
                self.failures
                    .push(format!("{key} at {:.3}s: {}", e.time_s, e.detail));
            }
            "waiting" => self.pending.push(key),
            "passed" => self.pending.retain(|k| k != &key),
            "on" => {
                self.active
                    .entry(e.profile.clone())
                    .or_default()
                    .push(e.node.clone());
                return;
            }
            "off" => {
                self.active
                    .entry(e.profile)
                    .or_default()
                    .retain(|n| *n != e.node);
                return;
            }
            "reset" => {
                self.active.clear();
                self.pending.clear();
            }
            _ => {}
        }
        self.events.push(e)
    }
    pub fn read(path: &Path) -> Result<Self, crate::SimulationError> {
        let mut report = Self::default();
        let reader = BufReader::new(File::open(path)?);
        for line in reader.lines() {
            let line = line?;
            report.push(serde_json::from_str(&line)?);
        }
        Ok(report)
    }
}
pub struct Trace(File);
impl Trace {
    pub const ENV: &'static str = "OZTON_SIM_BEHAVIOR_TRACE";
    pub fn path(log: &Path) -> PathBuf {
        log.with_extension("behavior.jsonl")
    }
    pub fn create(path: &Path) -> std::io::Result<Self> {
        File::create_new(path).map(Self)
    }
    pub fn record(&mut self, event: &Event) -> std::io::Result<()> {
        let mut bytes = serde_json::to_vec(event)?;
        bytes.push(b'\n');
        self.0.write_all(&bytes)
    }
}
