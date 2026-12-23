//! Collision geometry used by the physical field.
use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use rapier3d_f64::prelude::*;

use crate::{GamePieceKind, GamePieceSpec, GoalSpec, engineering::field};

impl GoalSpec {
    pub(crate) fn colliders(&self) -> [ColliderBuilder; 2] {
        let [x, y] = self.center_m;
        let base = self.riser_m + field::GOAL_BASE_THICKNESS_M;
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
        let p = self;
        let z_up = Rotation::from_rotation_x(FRAC_PI_2);
        let cylinder = |h, r| {
            (
                Pose::from_parts(Vector::ZERO, z_up),
                SharedShape::cylinder(h, r),
            )
        };
        let (h, r) = (p.half_len_m, p.radius_m);
        match p.kind {
            GamePieceKind::Cup => {
                // Hollow double-sided hexagonal rim + central divider (fast narrowphase & true pin nesting).
                let mut shapes = vec![cylinder(
                    field::PIECE_DIVIDER_HALF_THICKNESS_M,
                    r * field::CUP_WALL_RADIUS_RATIO,
                )];
                for i in 0..6 {
                    let q = Rotation::from_rotation_z(i as f64 * TAU / 6.0);
                    shapes.push((
                        Pose::from_parts(q * Vector::X * (r * field::CUP_WALL_RADIUS_RATIO), q),
                        SharedShape::cuboid(
                            r * field::CUP_WALL_HALF_THICKNESS_RATIO,
                            r * field::CUP_WALL_HALF_WIDTH_RATIO,
                            h,
                        ),
                    ));
                }
                ColliderBuilder::compound(shapes)
            }
            GamePieceKind::Pin => ColliderBuilder::compound(vec![
                cylinder(h, r),
                cylinder(
                    field::PIECE_DIVIDER_HALF_THICKNESS_M,
                    r * field::PIN_DIVIDER_RADIUS_RATIO,
                ),
            ]),
            _ => ColliderBuilder::cylinder(h, r).position(Pose::from_parts(Vector::ZERO, z_up)),
        }
    }
}
