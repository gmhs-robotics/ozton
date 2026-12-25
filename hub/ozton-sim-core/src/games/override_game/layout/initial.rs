//! Official 2026-2027 VEX V5 Override initial pin and cup layout in field coordinates
//! (+X East, +Y North, +Z Up; yaw 0 = North, +CCW).

use ozton_field::{
    catalog::initial,
    override_game::pieces::{CUPS, PINS},
};

use super::*;

pub(super) fn populate(field: &mut FieldSpec, skills: bool) {
    for (i, c) in CUPS.iter().enumerate() {
        field.pieces.push(cup(
            i,
            [c.center_m[0], c.center_m[1], field::CUP_HALF_LENGTH_M],
            Rotation::from_rotation_z(c.yaw_rad),
            c.gray_up,
        ));
    }
    for (i, c) in CUPS.iter().enumerate() {
        if let Some(v) = c.nested_pin_variant {
            add_pin(
                field,
                [
                    c.center_m[0],
                    c.center_m[1],
                    field::CUP_HALF_LENGTH_M + NESTED_PIN_OFFSET_M,
                ],
                Rotation::from_rotation_z(c.yaw_rad),
                v,
                Some(i),
            );
        }
    }
    for p in PINS {
        if p.goal && skills {
            continue;
        }
        let z = if p.lying {
            initial::LYING_PIN_Z_M
        } else {
            let goal = field
                .goals
                .iter()
                .find(|goal| goal.center_m == [p.center_m[0], p.center_m[1]])
                .expect("initial goal position");
            goal.top_m
                .max(goal.base_height() + field::PIN_HALF_LENGTH_M)
                + initial::GOAL_PIN_CLEARANCE_M
        };
        let tilt = if p.lying {
            initial::LYING_PIN_TILT_DEG.to_radians()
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
