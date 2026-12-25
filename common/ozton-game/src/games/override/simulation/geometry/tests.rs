use rapier3d_f64::parry::query::intersection_test;

use super::*;
use crate::simulation::{
    CompetitionField, MatchMode, games::override_game::OverrideCompetitionField,
};

#[test]
fn initial_pieces_rest_on_the_floor_or_clear_their_support()
-> Result<(), Box<dyn std::error::Error>> {
    let spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
    let pose = |piece: &GamePieceSpec| {
        Pose::from_parts(
            Vector::from(piece.pos_m),
            Rotation::from_array(piece.quat_xyzw),
        )
    };
    for piece in &spec.pieces {
        let shape = piece.default_collider().shape;
        if let Some(index) = piece.nested_in {
            let cup = &spec.pieces[index];
            assert!(
                !intersection_test(
                    &pose(piece),
                    shape.as_ref(),
                    &pose(cup),
                    cup.default_collider().shape.as_ref()
                )
                .map_err(|_| "unsupported intersection")?
                .intersecting,
                "overlap for {}",
                piece.id
            );
        } else if piece.kind == GamePieceKind::Cup
            || piece.quat_xyzw != Rotation::IDENTITY.to_array()
        {
            let bottom = shape.compute_aabb(&pose(piece)).mins.z;
            assert!(bottom.abs() < 1e-6, "{} bottom {bottom}", piece.id);
        } else {
            let goal = spec
                .goals
                .iter()
                .find(|goal| goal.center_m == piece.pos_m[..2])
                .ok_or("missing supporting goal")?;
            let bottom = shape.compute_aabb(&pose(piece)).mins.z;
            let clearance = crate::catalog::initial::GOAL_PIN_CLEARANCE_M;
            assert!(bottom >= goal.base_height() + clearance - 1e-6);
            assert!(piece.pos_m[2] >= goal.top_m + clearance);
        }
    }
    Ok(())
}
