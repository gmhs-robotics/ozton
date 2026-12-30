use ozton_analysis::log::{Row, Session};
use ozton_log::{PoseUncertainty, StreamId};

use super::Policy;
use crate::poses::MAX_AGE_S;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    Recorded,
    Interpolated,
    Kinematics,
    Predicted,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Missing {
    NoRecord,
    Invalid,
    Stale { age_s: f64 },
    Discontinuity,
    Unregistered,
    IncompatibleField,
    IncompatibleModel,
    NoModel,
    Policy,
    NoPredictionBounds,
    OutsideHorizon,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Record {
    pub stream: StreamId,
    pub line: usize,
    pub seconds: f64,
}

impl Record {
    pub(crate) fn from_row(row: &Row) -> Self {
        Self {
            stream: row.stream_id,
            line: row.line,
            seconds: row.time.expect("timed index"),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Evidence {
    /// Original channel name, including the method selector.
    pub channel: &'static str,
    pub origin: Origin,
    pub records: Vec<Record>,
    pub age_s: f64,
    pub uncertainty: PoseUncertainty,
}

impl Evidence {
    pub(super) fn live(channel: &'static str) -> Self {
        Self {
            channel,
            origin: Origin::Recorded,
            records: vec![],
            age_s: 0.,
            uncertainty: PoseUncertainty::default(),
        }
    }
    pub(crate) fn recorded(channel: &'static str, row: &Row, seconds: f64) -> Self {
        Self {
            records: vec![Record::from_row(row)],
            age_s: seconds - row.time.unwrap(),
            uncertainty: row.robot_pose().map(|p| p.uncertainty).unwrap_or_default(),
            ..Self::live(channel)
        }
    }
}

pub type Value<T> = Result<Sample<T>, Missing>;

#[derive(Clone, Debug)]
pub struct Sample<T> {
    pub value: T,
    pub evidence: Evidence,
}

/// A coherent pair never spans two devices, registration epochs, camera locks or gaps.
pub(super) fn continuous(s: &Session, a: &Row, b: &Row) -> bool {
    a.stream_id == b.stream_id
        && [
            "lock_id",
            "segment",
            "tag_id",
            "field_map_id",
            "field_map_revision",
            "model_revision",
        ]
        .into_iter()
        .all(|k| a.value(k) == b.value(k))
        && !reset_since(s, a, b.time.unwrap(), b.line)
}

pub(super) fn reset_since(s: &Session, row: &Row, t: f64, end_line: usize) -> bool {
    ["LOCALIZATION_REGISTER", "TELEMETRY_GAP"]
        .into_iter()
        .any(|key| {
            if key == "LOCALIZATION_REGISTER"
                && row.pose_role() != Some("robot")
                && !matches!(row.kind.as_str(), "MOTION_STEP" | "PATH_TICK")
            {
                return false;
            }
            s.rows_between(key, row.time.unwrap(), t).any(|r| {
                (r.time != row.time || r.line > row.line)
                    && (r.time != Some(t) || r.line < end_line)
            })
        })
}

pub(crate) struct Window<'a> {
    pub before: &'a Row,
    pub next: Option<&'a Row>,
    pub previous: Option<&'a Row>,
    pub max_age: f64,
}

impl<'a> Window<'a> {
    pub fn at(s: &'a Session, key: &str, t: f64, policy: Policy) -> Result<Self, Missing> {
        if !t.is_finite() {
            return Err(Missing::Invalid);
        }
        let indices = s.streams.get(key).ok_or(Missing::NoRecord)?;
        let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|at| at <= t));
        let (left, right) = indices.split_at(end);
        let before = &s.rows[*left.last().ok_or(Missing::NoRecord)?];
        let at = before.time.ok_or(Missing::Invalid)?;
        let age = t - at;
        if age > MAX_AGE_S {
            return Err(Missing::Stale { age_s: age });
        }
        if reset_since(s, before, t, usize::MAX) {
            return Err(Missing::Discontinuity);
        }
        let prior = left.partition_point(|&i| s.rows[i].time.is_some_and(|v| v < at));
        let previous = left[..prior]
            .last()
            .map(|&i| &s.rows[i])
            .filter(|r| continuous(s, r, before));
        // Permit one dropped update. Until cadence is known, use the existing
        // recording freshness ceiling, never the size of a future gap.
        let max_age = previous
            .and_then(|r| r.time)
            .map_or(MAX_AGE_S, |p| (2. * (at - p)).min(MAX_AGE_S));
        if age > max_age + f64::EPSILON * t.abs() {
            return Err(Missing::Stale { age_s: age });
        }
        let next = (policy != Policy::Observed && age > 0.)
            .then(|| {
                let next_time = s.rows[*right.first()?].time?;
                let n = right.partition_point(|&i| s.rows[i].time == Some(next_time));
                let next = &s.rows[right[n - 1]];
                (next_time - at <= max_age && continuous(s, before, next)).then_some(next)
            })
            .flatten();
        Ok(Self {
            before,
            next,
            previous,
            max_age,
        })
    }
}
