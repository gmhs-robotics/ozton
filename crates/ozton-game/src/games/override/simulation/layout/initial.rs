//! Official 2026-2027 VEX V5 Override initial pin and cup layout in field coordinates
//! (+X East, +Y North, +Z Up; yaw 0 = North, +CCW).

use std::sync::OnceLock;

use rapier3d_f64::{
    parry::query::{ShapeCastOptions, cast_shapes},
    prelude::{Collider, Vector},
};

use super::*;
use crate::{
    catalog::initial,
    override_game::pieces::{CUPS, PINS},
};

// Preserve the compile-time check that every upright pin has a matching goal.
const GOAL_INDICES: [Option<usize>; PINS.len()] = {
    let goals = OverrideField::MATCH_PORTABLE.goals();
    let mut indices = [None; PINS.len()];
    let mut i = 0;
    while i < PINS.len() {
        if !PINS[i].lying {
            let [x, y] = PINS[i].center_m;
            let mut j = 0;
            while j < goals.len() && (goals[j].center.x != x || goals[j].center.y != y) {
                j += 1;
            }
            assert!(j < goals.len(), "upright pin must start on a goal");
            indices[i] = Some(j);
        }
        i += 1;
    }
    indices
};

// The pin flange can meet the rim before the divider reaches the top.
// Compute first contact directly from the two installed collision shapes.
#[expect(
    clippy::expect_used,
    reason = "Each stock pin must have a supporting surface."
)]
fn supported_height(support: Collider, piece: &GamePieceSpec) -> f64 {
    let pin = piece.default_collider().build();
    let mut start = ozton_rigid_body::pose(piece.pos_m, piece.quat_xyzw);
    start.translation.z =
        support.compute_aabb().maxs.z + piece.half_len_m + initial::GOAL_PIN_CLEARANCE_M;
    let contact = cast_shapes(
        &start,
        -Vector::Z,
        pin.shape(),
        support.position(),
        Vector::ZERO,
        support.shape(),
        ShapeCastOptions::with_max_time_of_impact(start.translation.z),
    )
    .expect("supported CAD contact query")
    .expect("starting pin must contact its support");
    start.translation.z - contact.time_of_impact
}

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
            // Stock cups and their pins share a yaw. Use the same local
            // contact height for every stack, without loader release clearance.
            static NESTED_Z: OnceLock<f64> = OnceLock::new();
            let cup = &field.pieces[i];
            let mut piece = pin(
                field.pieces.len() - CUPS.len(),
                cup.pos_m,
                Rotation::from_rotation_z(c.yaw_rad),
                v,
                Some(i),
            );
            piece.pos_m[2] = *NESTED_Z.get_or_init(|| {
                let support = cup
                    .default_collider()
                    .position(ozton_rigid_body::pose(cup.pos_m, cup.quat_xyzw))
                    .build();
                supported_height(support, &piece)
            });
            field.pieces.push(piece);
        }
    }
    static HEIGHTS: [OnceLock<f64>; PINS.len()] = [const { OnceLock::new() }; PINS.len()];
    for (i, p) in PINS.into_iter().enumerate() {
        if p.goal && skills {
            continue;
        }
        let tilt = if p.lying {
            stack::LYING_PIN_TILT_DEG.to_radians()
        } else {
            0.
        };
        let rotation = Rotation::from_rotation_z(p.yaw_rad) * Rotation::from_rotation_x(tilt);
        let mut piece = pin(
            field.pieces.len() - CUPS.len(),
            [p.center_m[0], p.center_m[1], stack::LYING_PIN_Z_M],
            rotation,
            p.variant,
            None,
        );
        if let Some(index) = GOAL_INDICES[i] {
            // Stock layouts share immutable goal and pin geometry.
            piece.pos_m[2] = *HEIGHTS[i].get_or_init(|| {
                supported_height(field.goals[index].stock_collider().build(), &piece)
            });
        }
        field.pieces.push(piece);
    }
}
