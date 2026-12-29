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
                let cad = match mesh {
                    ObstacleMesh::LoaderBody => &cad::LOADER_BODY,
                    ObstacleMesh::LoaderRail => &cad::LOADER_RAIL,
                };
                ColliderBuilder::new(cad.shape(Vector::ONE)).position(at)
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
        let ground = sim.insert_body(RigidBodyBuilder::fixed());
        if use_cad {
            f.install_portable_cad(sim, ground, &bind);
        } else {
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
                    bind(g.cad_collider(), GOAL + i as u128, surfaces::GOAL),
                    None,
                );
                continue;
            }
            for builder in g.colliders() {
                sim.insert_collider(bind(builder, GOAL + i as u128, surfaces::GOAL), None);
            }
        }
        for (i, t) in f.toggles.iter().enumerate() {
            // The bar can touch its seats but is constrained to the slots
            // of the perimeter body. Keep the seats separate from that body.
            if use_cad {
                sim.insert_collider(bind(t.cad_mount(), WALL, surfaces::TOGGLE_SEAT), None);
            } else {
                for seat in t.seats() {
                    sim.insert_collider(bind(seat, WALL, surfaces::TOGGLE_SEAT), None);
                }
            }
            let (body, shape, hinge) = t.builders(use_cad);
            let (bar, _) = sim.insert(body, bind(shape, TOGGLE_BASE + i as u128, surfaces::TOGGLE));
            sim.insert_impulse_joint(ground, bar, hinge);
            handles.push(bar);
        }
        handles
    }

    fn install_portable_cad(
        &self,
        sim: &mut PhysicsWorld,
        ground: RigidBodyHandle,
        bind: &impl Fn(ColliderBuilder, u128, ContactMaterial) -> ColliderBuilder,
    ) {
        use crate::{catalog::render_geometry, portable};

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
                    ColliderBuilder::new(wall.shape(scale)),
                    WALL,
                    self.wall_material,
                ),
                Some(ground),
            );
        }
        let tile = cad::TILE.shape(scale);
        for column in 0..6 {
            for row in 0..6 {
                let offset = |index| (f64::from(index) - 2.5) * render_geometry::TILE_PITCH;
                // Keep the physical walking surface at the field datum.
                let at = Pose::from_parts(
                    Vector::new(x * offset(column), y * offset(row), 0.),
                    Rotation::from_rotation_x(std::f64::consts::PI),
                );
                sim.insert_collider(
                    bind(
                        ColliderBuilder::new(tile.clone())
                            .position(at)
                            .restitution(self.floor_restitution),
                        FLOOR,
                        self.floor_material,
                    ),
                    None,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests;
