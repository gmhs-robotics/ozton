//! Referee geometry independent of contact sensing and the physics engine.

use crate::{Alliance, catalog::referee};

pub(super) fn autonomous_side(alliance: Alliance, [x, y]: [f64; 2]) -> f64 {
    (x + y)
        * if alliance == Alliance::Blue {
            1.0
        } else {
            -1.0
        }
}

pub(super) fn overlaps_shared_area([x, y]: [f64; 2], radius_m: f64) -> bool {
    let margin = core::f64::consts::SQRT_2 * radius_m;
    (x + y).abs() <= referee::AUTON_LINE_M + margin
        || x.abs() + y.abs() <= referee::MIDFIELD_LINE_M + margin
}
