//! Field bodies and contact IDs. The host binds IDs and materials to its
//! collider metadata, keeping robot and sensor flags independent of the game.
use ozton_rigid_body::{collider, materials::ContactMaterial, pose};
use rapier3d_f64::prelude::*;

use super::{FieldSpec, ObstacleMesh, ObstacleShape, StaticObstacleSpec};
use crate::simulation::{
    games::override_game::{MATCH, SKILLS, cad},
    surfaces,
};

pub const FLOOR: u128 = 2;
pub const WALL: u128 = 3;
pub const OBSTACLE: u128 = 1 << 32;
pub const GOAL: u128 = 2 << 32;
pub const TOGGLE_BASE: u128 = 3 << 32;
pub const PIECE: u128 = 4 << 32;

impl StaticObstacleSpec {
    fn collider(&self) -> ColliderBuilder {
        let at = pose(self.pos_m, self.quat_xyzw);
        let builder = match &self.shape {
            ObstacleShape::Primitive(shape) => collider(shape, at),
            ObstacleShape::Mesh { mesh } => {
                let shape = match mesh {
                    ObstacleMesh::LoaderBody => cad::chute(),
                    ObstacleMesh::LoaderRail => cad::rail(),
                };
                ColliderBuilder::new(shape).position(at)
            }
        };
        builder.restitution(self.restitution)
    }

    pub fn bounds_m(&self) -> ([f64; 3], [f64; 3]) {
        let collider = self.collider().build();
        let bounds = collider.compute_aabb();
        (bounds.mins.to_array(), bounds.maxs.to_array())
    }
}

impl FieldSpec {
    /// Install the fixed geometry and return moving fixture handles in layout order.
    pub fn install_fixtures(
        &self,
        sim: &mut PhysicsWorld,
        bind: impl Fn(ColliderBuilder, u128, ContactMaterial) -> ColliderBuilder,
    ) -> Vec<RigidBodyHandle> {
        let f = self;
        let mut handles = Vec::with_capacity(f.toggles.len());
        let [x, y] = f.half_extents_m;
        let (t, h) = (f.wall_thickness_m * 0.5, f.wall_height_m * 0.5);
        let use_cad = ["empty", MATCH.id, SKILLS.id].contains(&f.id.as_str());
        // Interlocked tiles form a continuous, level surface. Use one solid
        // contact patch across seams and omit the underside's molded detail.
        sim.insert_collider(
            bind(
                ColliderBuilder::cuboid(x + 2.0 * t, y + 2.0 * t, 0.05)
                    .translation(-Vector::Z * 0.05)
                    .restitution(f.floor_restitution)
                    .restitution_combine_rule(CoefficientCombineRule::Max),
                FLOOR,
                f.floor_material,
            ),
            None,
        );
        let ground = sim.insert_body(RigidBodyBuilder::fixed());
        if use_cad {
            f.install_portable_walls(sim, ground, &bind);
        } else {
            // Mount the hinges on the perimeter body. Linked parts do not
            // collide with their own support, but still contact robots and pieces.
            for s in [-1.0, 1.0] {
                for (dx, dy, px, py) in
                    [(x + 2.0 * t, t, 0.0, s * (y + t)), (t, y, s * (x + t), 0.0)]
                {
                    sim.insert_collider(
                        bind(
                            ColliderBuilder::cuboid(dx, dy, h).translation(Vector::new(px, py, h)),
                            WALL,
                            f.wall_material,
                        ),
                        Some(ground),
                    );
                }
            }
        }
        for (i, o) in f.static_obstacles.iter().enumerate() {
            sim.insert_collider(bind(o.collider(), OBSTACLE + i as u128, o.material), None);
        }
        for (i, g) in f.goals.iter().enumerate() {
            if use_cad {
                sim.insert_collider(
                    bind(g.stock_collider(), GOAL + i as u128, surfaces::GOAL),
                    None,
                );
                continue;
            }
            for builder in g.colliders() {
                sim.insert_collider(bind(builder, GOAL + i as u128, surfaces::GOAL), None);
            }
        }
        for (i, t) in f.toggles.iter().enumerate() {
            // The slot joint constrains the axle. Only the CAD-derived seats
            // contact the bar here, so axle contacts cannot fight the joint.
            for seat in t.seats() {
                sim.insert_collider(bind(seat, WALL, surfaces::TOGGLE_SEAT), None);
            }
            let (body, shape, hinge) = t.builders();
            let (bar, _) = sim.insert(body, bind(shape, TOGGLE_BASE + i as u128, surfaces::TOGGLE));
            sim.insert_impulse_joint(ground, bar, hinge);
            handles.push(bar);
        }
        handles
    }

    fn install_portable_walls(
        &self,
        sim: &mut PhysicsWorld,
        ground: RigidBodyHandle,
        bind: &impl Fn(ColliderBuilder, u128, ContactMaterial) -> ColliderBuilder,
    ) {
        use crate::portable;

        let [x, y] = self.half_extents_m.map(|h| h / portable::HALF_SPAN.value);
        let scale = Vector::new(x, y, 1.);
        for wall in [
            &cad::WALL_EAST,
            &cad::WALL_WEST,
            &cad::WALL_SOUTH,
            &cad::WALL_NORTH,
        ] {
            sim.insert_collider(
                bind(
                    ColliderBuilder::new(wall.shape(scale))
                        .restitution(crate::catalog::field::PORTABLE_WALL_RESTITUTION)
                        .restitution_combine_rule(CoefficientCombineRule::Max),
                    WALL,
                    self.wall_material,
                ),
                Some(ground),
            );
        }
    }
}

#[cfg(test)]
mod tests;
