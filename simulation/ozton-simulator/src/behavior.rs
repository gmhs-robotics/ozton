//! Host-side behavior graphs. Game payloads belong to the field implementation.
mod groups;
mod program;
mod runtime;
mod schedule;
mod storage;
fn zero_position(xy: &[f32; 2]) -> bool {
    *xy == [0.; 2]
}
mod trace;
use std::collections::BTreeMap;

pub use runtime::Runner;
use serde::{Deserialize, Serialize};
pub use trace::{Event, Report, Trace};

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
