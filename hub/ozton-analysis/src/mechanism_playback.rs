//! Sample recorded mechanism coordinates on the replay timeline.
use ozton_log::{JointPosition, JointSource, JointUnit};

use crate::log::{Row, Session};

pub const MAX_GAP_S: f64 = 0.25;
const PREFIX: &str = "JOINT_POSITION [";

pub fn has_joints(session: &Session) -> bool {
    session
        .streams
        .range(PREFIX.to_owned()..)
        .next()
        .is_some_and(|(stream, _)| stream.starts_with(PREFIX))
}

/// Sample each mechanism stream independently. Interpolate between nearby
/// measurements and otherwise hold only while the preceding sample is fresh.
pub fn at(session: &Session, time: f64) -> impl Iterator<Item = JointPosition<'_>> {
    session
        .streams
        .range(PREFIX.to_owned()..)
        .take_while(|(stream, _)| stream.starts_with(PREFIX))
        .filter_map(move |(_, indices)| {
            let (before, after) = session.surrounding(indices, time);
            let before = before?;
            let before_at = before.time?;
            let age = time - before_at;
            if age > MAX_GAP_S {
                return None;
            }
            let mut joint = read_joint(before)?;
            if age == 0.0 {
                return Some(joint);
            }
            let Some(next) = after else {
                return Some(joint);
            };
            let span = next.time? - before_at;
            if span > MAX_GAP_S {
                return Some(joint);
            }
            if let Some(next) = read_joint(next).filter(|next| next.unit == joint.unit) {
                let fraction = age / span;
                let lerp = |before, after| before * (1.0 - fraction) + after * fraction;
                joint.position = lerp(joint.position, next.position);
                joint.velocity = joint
                    .velocity
                    .zip(next.velocity)
                    .map(|(before, after)| lerp(before, after));
            }
            Some(joint)
        })
}

pub fn read_joint(row: &Row) -> Option<JointPosition<'_>> {
    let source = match row.text("source") {
        "robot" => JointSource::Robot,
        "truth" | "simulation" => JointSource::Reference,
        _ => return None,
    };
    let unit = match row.text("unit") {
        "m" => JointUnit::Metres,
        "rad" => JointUnit::Radians,
        _ => return None,
    };
    let name = row.text("name");
    if name.is_empty() {
        return None;
    }
    Some(JointPosition {
        source,
        name,
        unit,
        position: row
            .num("position")
            .filter(|value| (*value as f32).is_finite())?,
        velocity: row
            .num("velocity")
            .filter(|value| (*value as f32).is_finite()),
    })
}
