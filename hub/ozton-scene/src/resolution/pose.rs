use ozton_analysis::log::Session;
use ozton_log::PoseUncertainty;

use super::{Evidence, Missing, Origin, Policy, Record, Sample, Value, evidence::Window};
use crate::{
    poses::{Pose, Source},
    simulation::{self, SessionTruth, TRUTH_POSE_STREAM},
};

const REGISTER: &str = "LOCALIZATION_REGISTER";
const ROBOT: &str = "ROBOT_POSE [source=robot]";

fn angle(a: f32, b: f32, u: f32) -> f32 {
    let (sin, cos) = (b - a).sin_cos();
    a + sin.atan2(cos) * u
}

fn lerp(a: Pose, b: Pose, u: f32) -> Pose {
    Pose {
        x: a.x + (b.x - a.x) * u,
        y: a.y + (b.y - a.y) * u,
        h: angle(a.h, b.h, u),
    }
}

pub(crate) fn truth(s: &Session, t: f64, policy: Policy) -> Value<SessionTruth> {
    let window = Window::at(s, TRUTH_POSE_STREAM, t, policy)?;
    let mut value = simulation::read_truth_row(window.before).ok_or(Missing::Invalid)?;
    let mut evidence = Evidence::recorded(TRUTH_POSE_STREAM, window.before, t);
    if let Some(b) = window.next
        && let Some(next) = simulation::read_truth_row(b)
    {
        let a = &mut value.pose;
        let z = next.pose;
        let u = (evidence.age_s / (b.time.unwrap() - window.before.time.unwrap())) as f32;
        a.x += (z.x - a.x) * u;
        a.y += (z.y - a.y) * u;
        a.z += (z.z - a.z) * u;
        a.heading = angle(a.heading, z.heading, u);
        a.pitch = angle(a.pitch, z.pitch, u);
        a.roll = angle(a.roll, z.roll, u);
        evidence.origin = Origin::Interpolated;
        evidence.records.push(Record::from_row(b));
        evidence.uncertainty = PoseUncertainty::default();
    }
    Ok(Sample { value, evidence })
}

/// A validated constant-velocity model for a specific entity. Rates bound the
/// additional one-sigma error per second in X, Y and heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PredictionBounds {
    pub horizon_s: f64,
    pub error_rates: [f64; 3],
}

/// Whether any recorded stream can resolve a field pose at some time. View
/// selection uses this instead of a timed sample so cadence gaps, which
/// `estimate` correctly reports as stale, do not change what is rendered.
pub(crate) fn recorded(s: &Session) -> bool {
    let has = |key: &str| s.streams.contains_key(key);
    has(Source::Camera.stream())
        || has(Source::Fusion.stream())
        || has(REGISTER) && [ROBOT, "MOTION_STEP", "PATH_TICK"].into_iter().any(has)
}

pub(crate) fn estimate(s: &Session, t: f64, policy: Policy, source: Option<Source>) -> Value<Pose> {
    if let Some(source) = source {
        return sample(s, t, policy, source.stream(), Some(source));
    }
    let reg = s.latest(REGISTER, t).ok_or(Missing::Unregistered)?;
    let mut reason = Missing::NoRecord;
    for key in [ROBOT, "MOTION_STEP", "PATH_TICK"] {
        match sample(s, t, policy, key, None) {
            Ok(mut result) => {
                result.evidence.records.push(Record::from_row(reg));
                return Ok(result);
            }
            Err(e) if e != Missing::NoRecord => reason = e,
            _ => {}
        }
    }
    Err(reason)
}

fn sample(
    s: &Session,
    t: f64,
    policy: Policy,
    key: &'static str,
    source: Option<Source>,
) -> Value<Pose> {
    let w = Window::at(s, key, t, policy)?;
    let read = |row| match source {
        Some(source) => source.pose(row).ok_or(Missing::IncompatibleField),
        None => Pose::read(row).ok_or(Missing::Invalid),
    };
    let mut value = read(w.before)?;
    let mut evidence = Evidence::recorded(key, w.before, t);
    if let Some(b) = w.next
        && let Ok(next) = read(b)
    {
        let fraction = evidence.age_s / (b.time.unwrap() - w.before.time.unwrap());
        value = lerp(value, next, fraction as f32);
        evidence.origin = Origin::Interpolated;
        evidence.records.push(Record::from_row(b));
        // Endpoint correlation is not recorded.
        evidence.uncertainty = PoseUncertainty::default();
    }
    Ok(Sample { value, evidence })
}

pub(super) fn predict(
    s: &Session,
    t: f64,
    current: &Sample<Pose>,
    bounds: Option<PredictionBounds>,
) -> Value<Pose> {
    let mut evidence = current.evidence.clone();
    if evidence.age_s == 0. || evidence.origin == Origin::Interpolated {
        return Ok(current.clone());
    }
    let bounds = bounds
        .filter(|b| {
            b.horizon_s.is_finite()
                && b.horizon_s > 0.
                && b.error_rates.iter().all(|v| v.is_finite() && *v >= 0.)
        })
        .ok_or(Missing::NoPredictionBounds)?;
    let w = Window::at(s, evidence.channel, t, Policy::Reconstructed)?;
    let prior = w.previous.ok_or(Missing::NoRecord)?;
    let period = w.before.time.unwrap() - prior.time.unwrap();
    if w.next.is_some() || evidence.age_s > bounds.horizon_s.min(period) || period > w.max_age {
        return Err(Missing::OutsideHorizon);
    }
    let earlier = Pose::read(prior).ok_or(Missing::Invalid)?;
    let u = evidence.age_s / period;
    let value = lerp(earlier, current.value, (1. + u) as f32);
    let a = prior
        .robot_pose()
        .ok_or(Missing::NoPredictionBounds)?
        .uncertainty;
    let b = evidence.uncertainty;
    // Triangle inequality, with no assumption of independent endpoint errors.
    let bound = |old: Option<f64>, new: Option<f64>, rate: f64| {
        Some(u * old? + (1. + u) * new? + rate * evidence.age_s).filter(|v| v.is_finite())
    };
    let [x, y, h] = bounds.error_rates;
    let sigma = PoseUncertainty {
        x_std_m: bound(a.x_std_m, b.x_std_m, x),
        y_std_m: bound(a.y_std_m, b.y_std_m, y),
        heading_std_rad: bound(a.heading_std_rad, b.heading_std_rad, h),
    };
    if sigma.x_std_m.is_none() || sigma.y_std_m.is_none() || sigma.heading_std_rad.is_none() {
        return Err(Missing::NoPredictionBounds);
    }
    evidence.origin = Origin::Predicted;
    evidence.records.push(Record::from_row(prior));
    evidence.uncertainty = sigma;
    Ok(Sample { value, evidence })
}
