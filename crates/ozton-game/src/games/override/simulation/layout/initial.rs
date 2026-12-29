//! Official 2026-2027 VEX V5 Override initial pin and cup layout in field coordinates
//! (+X East, +Y North, +Z Up; yaw 0 = North, +CCW).

use super::*;
use crate::{
    catalog::initial,
    override_game::pieces::{CUPS, PINS},
};

// Resolve upright pins against the same goal definitions as the field.
// A misplaced pin fails the build before a match can be started.
const PIN_HEIGHTS_M: [f64; PINS.len()] = {
    let goals = OverrideField::MATCH_PORTABLE.goals();
    let mut heights = [stack::LYING_PIN_Z_M; PINS.len()];
    let mut i = 0;
    while i < PINS.len() {
        if !PINS[i].lying {
            let [x, y] = PINS[i].center_m;
            let mut j = 0;
            while j < goals.len() && (goals[j].center.x != x || goals[j].center.y != y) {
                j += 1;
            }
            assert!(j < goals.len(), "upright pin must start on a goal");
            let kind = goals[j].kind;
            let base = kind.riser_height().value + field::GOAL_BASE_THICKNESS_M;
            heights[i] = kind.height().value.max(base + stack::PIN_HALF_LENGTH_M)
                + initial::GOAL_PIN_CLEARANCE_M;
        }
        i += 1;
    }
    heights
};

pub(super) fn populate(field: &mut FieldSpec, skills: bool) {
    for (i, c) in CUPS.iter().enumerate() {
        field.pieces.push(cup(
            i,
            [c.center_m[0], c.center_m[1], stack::CUP_HALF_LENGTH_M],
            Rotation::from_rotation_z(c.yaw_rad),
            c.gray_up,
        ));
    }
    for (i, c) in CUPS.iter().enumerate() {
        if let Some(v) = c.nested_pin_variant {
            add_pin(
                field,
                stack::nested_pin_center_m(field.pieces[i].pos_m, [0., 0., 1.], false),
                Rotation::from_rotation_z(c.yaw_rad),
                v,
                Some(i),
            );
        }
    }
    for (p, z) in PINS.into_iter().zip(PIN_HEIGHTS_M) {
        if p.goal && skills {
            continue;
        }
        let tilt = if p.lying {
            stack::LYING_PIN_TILT_DEG.to_radians()
        } else {
            0.
        };
        add_pin(
            field,
            [p.center_m[0], p.center_m[1], z],
            Rotation::from_rotation_z(p.yaw_rad) * Rotation::from_rotation_x(tilt),
            p.variant,
            None,
        );
    }
}

fn add_pin(
    field: &mut FieldSpec,
    pos_m: [f64; 3],
    q: Rotation,
    variant: u8,
    nested_in: Option<usize>,
) {
    field.pieces.push(pin(
        field.pieces.len() - CUPS.len(),
        pos_m,
        q,
        variant,
        nested_in,
    ));
}
