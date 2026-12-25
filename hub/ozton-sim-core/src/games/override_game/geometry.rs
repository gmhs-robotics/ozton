//! Collision geometry used by the physical field.
use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use ozton_field::catalog::stack;
use rapier3d_f64::prelude::*;

use crate::{GamePieceKind, GamePieceSpec, GoalSpec, engineering::field};

impl GoalSpec {
    pub(super) fn base_height(&self) -> f64 {
        self.riser_m + field::GOAL_BASE_THICKNESS_M
    }

    pub(crate) fn colliders(&self) -> [ColliderBuilder; 2] {
        let [x, y] = self.center_m;
        let base = self.base_height();
        [
            ring(0., self.housing_half_m, base * 0.5).translation(Vector::new(x, y, base * 0.5)),
            ring(
                self.opening_radius_m,
                self.upper_half_m,
                (self.top_m - base) * 0.5,
            )
            .translation(Vector::new(x, y, (self.top_m + base) * 0.5)),
        ]
    }
}
// An octagonal rim made of individual convex wedges leaves the opening hollow.
fn ring(inner: f64, outer: f64, half_height: f64) -> ColliderBuilder {
    let mut shapes = Vec::new();
    for i in 0..8 {
        let mut vertices = Vec::new();
        for x in [inner, outer] {
            for sign in [-1.0, 1.0] {
                for z in [-half_height, half_height] {
                    vertices.push(Vector::new(x, sign * x * (PI / 8.0).tan(), z));
                }
            }
        }
        if let Some(hull) = SharedShape::convex_hull(&vertices) {
            shapes.push((
                Pose::from_parts(
                    Vector::ZERO,
                    Rotation::from_rotation_z(i as f64 * FRAC_PI_4),
                ),
                hull,
            ));
        }
    }
    if shapes.is_empty() {
        ColliderBuilder::cylinder(half_height, outer)
    } else {
        ColliderBuilder::compound(shapes)
    }
}

impl GamePieceSpec {
    pub(crate) fn default_collider(&self) -> ColliderBuilder {
        use std::sync::OnceLock;
        // All stock pieces share their immutable geometry. Rapier computes
        // the inertia of each proxy using the mass assigned by the catalog.
        static PIN: OnceLock<SharedShape> = OnceLock::new();
        static CUP: OnceLock<SharedShape> = OnceLock::new();
        // Recorded pieces may have dimensions from an older asset revision.
        let (cache, radius, half, build): (_, _, _, fn(f64, f64) -> SharedShape) = match self.kind {
            GamePieceKind::Cup => (
                &CUP,
                stack::CUP_RADIUS_M,
                stack::CUP_HALF_LENGTH_M,
                cup_shape,
            ),
            GamePieceKind::Pin => (
                &PIN,
                stack::PIN_RADIUS_M,
                stack::PIN_HALF_LENGTH_M,
                pin_shape,
            ),
            _ => {
                return ColliderBuilder::cylinder(self.half_len_m, self.radius_m).position(
                    Pose::from_parts(Vector::ZERO, Rotation::from_rotation_x(FRAC_PI_2)),
                );
            }
        };
        let shape = if self.radius_m == radius && self.half_len_m == half {
            cache.get_or_init(|| build(1., 1.)).clone()
        } else {
            build(self.radius_m / radius, self.half_len_m / half)
        };
        ColliderBuilder::new(shape)
    }
}

fn pin_shape(radial: f64, axial: f64) -> SharedShape {
    let vertices = stack::PIN_HULL.map(|[x, y, z]| Vector::new(x * radial, y * radial, z * axial));
    SharedShape::convex_hull(&vertices).expect("nondegenerate CAD pin")
}

// The pin nests from either end. A single convex hull would seal the openings.
// Approximate the taper with wedges between the wall section and the thin lip.
fn cup_shape(radial: f64, axial: f64) -> SharedShape {
    let divider = stack::CUP_DIVIDER_HALF_THICKNESS_M;
    let mut shapes = vec![(
        Pose::from_parts(Vector::ZERO, Rotation::from_rotation_x(FRAC_PI_2)),
        SharedShape::cylinder(divider * axial, stack::CUP_WALL_OUTER_RADIUS_M * radial),
    )];
    const SIDES: usize = stack::CUP_WALL_SEGMENTS;
    let step = TAU / SIDES as f64;
    let mut vertices = Vec::new();
    for angle in [-step / 2., step / 2.] {
        let (y, x) = angle.sin_cos();
        for (z, inner, outer) in [
            (
                divider,
                stack::CUP_WALL_INNER_RADIUS_M,
                stack::CUP_WALL_OUTER_RADIUS_M,
            ),
            (
                stack::CUP_HALF_LENGTH_M,
                stack::CUP_RIM_INNER_RADIUS_M,
                stack::CUP_RADIUS_M,
            ),
        ] {
            for r in [inner, outer] {
                vertices.push(Vector::new(x * r * radial, y * r * radial, z * axial));
            }
        }
    }
    let wedge = SharedShape::convex_hull(&vertices).expect("nondegenerate CAD cup wall");
    for i in 0..SIDES {
        for flip in [0., PI] {
            let rotation =
                Rotation::from_rotation_z(i as f64 * step) * Rotation::from_rotation_x(flip);
            shapes.push((Pose::from_parts(Vector::ZERO, rotation), wedge.clone()));
        }
    }
    SharedShape::compound(shapes)
}

#[cfg(test)]
mod tests {
    use rapier3d_f64::parry::query::intersection_test;

    use super::*;
    use crate::{CompetitionField, MatchMode, games::override_game::OverrideCompetitionField};

    #[test]
    fn initial_pieces_rest_on_the_floor_or_clear_their_support() {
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
                    .unwrap()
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
                    .unwrap();
                let bottom = shape.compute_aabb(&pose(piece)).mins.z;
                let clearance = ozton_field::catalog::initial::GOAL_PIN_CLEARANCE_M;
                assert!(bottom >= goal.base_height() + clearance - 1e-6);
                assert!(piece.pos_m[2] >= goal.top_m + clearance);
            }
        }
    }
}
