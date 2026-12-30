//! Decode a single recorded mechanism observation.
use ozton_log::{JointPosition, JointSource, JointUnit};

use crate::log::Row;

pub const MAX_GAP_S: f64 = 0.25;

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
