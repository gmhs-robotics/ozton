//! Field bodies and contact IDs. The host binds IDs and materials to its
//! collider metadata, keeping robot and sensor flags independent of the game.
use ozton_rigid_body::{collider, materials::ContactMaterial, pose};
use rapier3d_f64::prelude::*;

use super::FieldSpec;
use crate::simulation::surfaces;

pub const FLOOR: u128 = 2;
pub const WALL: u128 = 3;
pub const OBSTACLE: u128 = 1 << 32;
pub const GOAL: u128 = 2 << 32;
pub const TOGGLE_BASE: u128 = 3 << 32;
pub const PIECE: u128 = 4 << 32;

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
        sim.insert_collider(
            bind(
                ColliderBuilder::cuboid(x + 2.0 * t, y + 2.0 * t, 0.05)
                    .translation(-Vector::Z * 0.05)
                    .restitution(f.floor_restitution),
                FLOOR,
                f.floor_material,
            ),
            None,
        );
        // Mount the hinges on the perimeter body. Linked parts do not
        // collide with their own support, but still contact robots and pieces.
        let ground = sim.insert_body(RigidBodyBuilder::fixed());
        for s in [-1.0, 1.0] {
            for (dx, dy, px, py) in [(x + 2.0 * t, t, 0.0, s * (y + t)), (t, y, s * (x + t), 0.0)] {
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
        for (i, o) in f.static_obstacles.iter().enumerate() {
            sim.insert_collider(
                bind(
                    collider(&o.shape, pose(o.pos_m, o.quat_xyzw)).restitution(o.restitution),
                    OBSTACLE + i as u128,
                    o.material,
                ),
                None,
            );
        }
        for (i, g) in f.goals.iter().enumerate() {
            for builder in g.colliders() {
                sim.insert_collider(bind(builder, GOAL + i as u128, surfaces::GOAL), None);
            }
        }
        for (i, t) in f.toggles.iter().enumerate() {
            // The bar can touch its seats but is constrained to the slots
            // of the perimeter body. Keep the seats separate from that body.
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
}
