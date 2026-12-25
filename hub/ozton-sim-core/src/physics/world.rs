//! Rapier 3D field construction in a Z-up field frame.

use core::f64::consts::{FRAC_PI_2, PI, TAU};

use rapier3d_f64::prelude::*;

use super::{
    FieldSpec,
    contact_materials::{MaterialHooks, collider_material},
};
use crate::{ColliderShape, GamePieceSpec};

pub(super) const G: f64 = crate::engineering::imu::STANDARD_GRAVITY_M_S2;

pub(crate) fn integration_parameters() -> IntegrationParameters {
    // Rapier pads each broad-phase bound by 4% of the characteristic length.
    // Use a wheel-sized part (4 mm padding) instead of a human (40 mm).
    // Positions, predictive contacts and velocity limits stay in SI units.
    const PART_LENGTH_M: f64 = 0.1;
    let mut parameters = IntegrationParameters {
        length_unit: PART_LENGTH_M,
        dt: super::PHYSICS_TICK.as_secs_f64(),
        num_solver_iterations: 8,
        normalized_allowed_linear_error: super::CONTACT_TOLERANCE_M / PART_LENGTH_M,
        normalized_prediction_distance: 0.002 / PART_LENGTH_M,
        ..Default::default()
    };
    parameters.normalized_max_corrective_velocity /= PART_LENGTH_M;
    parameters.normalized_max_linear_velocity /= PART_LENGTH_M;
    parameters.soft_bodies.recovery.recovery_pace /= PART_LENGTH_M;
    parameters.contact_softness.natural_frequency = 200.0;
    parameters.static_contact_softness.natural_frequency = 200.0;
    parameters
}

pub(super) const ROBOT: u128 = 1;
pub(super) const FLOOR: u128 = 2;
pub(super) const WALL: u128 = 3;
pub(super) const OBSTACLE: u128 = 1 << 32;
pub(super) const GOAL: u128 = 2 << 32;
pub(super) const TOGGLE_BASE: u128 = 3 << 32;
pub(super) const PIECE: u128 = 4 << 32;

/// The shared field, game pieces, and Rapier solver. Robot handles live in each robot binding.
#[derive(Default)]
pub(super) struct PhysicsScene {
    pub sim: rapier3d_f64::prelude::PhysicsWorld,
    pub pieces: Vec<RigidBodyHandle>,
    pub toggles: Vec<RigidBodyHandle>,
}

pub(crate) fn pose(p: [f64; 3], q: [f64; 4]) -> Pose {
    let rot = Rotation::from_array(q);
    let rot = if rot.length_squared() > 1e-12 {
        rot.normalize()
    } else {
        Rotation::IDENTITY
    };
    Pose::from_parts(p.into(), rot)
}

pub(crate) fn collider(shape: &ColliderShape, mut at: Pose) -> ColliderBuilder {
    let c = match *shape {
        ColliderShape::Box {
            half_extents_m: [x, y, z],
        } => ColliderBuilder::cuboid(x.max(1e-4), y.max(1e-4), z.max(1e-4)),
        ColliderShape::Cylinder {
            half_height_m,
            radius_m,
        } => {
            at.rotation *= Rotation::from_rotation_x(FRAC_PI_2);
            ColliderBuilder::cylinder(half_height_m.max(1e-4), radius_m.max(1e-4))
        }
        ColliderShape::Sphere { radius_m } => ColliderBuilder::ball(radius_m.max(1e-4)),
        ColliderShape::ConvexPoints { ref points_m } => {
            let points: Vec<_> = points_m.iter().copied().map(Vector::from).collect();
            ColliderBuilder::convex_hull(&points)
                .unwrap_or_else(|| ColliderBuilder::cuboid(0.05, 0.05, 0.05))
        }
    };
    c.position(at)
}

impl GamePieceSpec {
    pub(super) fn collider(
        &self,
        material: &crate::field::setup::PieceMaterial,
    ) -> ColliderBuilder {
        self.shape
            .as_ref()
            .map_or_else(
                || self.default_collider(),
                |shape| collider(shape, Pose::IDENTITY),
            )
            .mass(self.mass_kg)
            .restitution(material.restitution)
    }
}

impl PhysicsScene {
    pub fn new(field: &FieldSpec, parts: Option<&crate::field::setup::FieldComponents>) -> Self {
        let mut e = Self::default();
        e.sim.gravity = -Vector::Z * G;
        e.sim.integration_parameters = integration_parameters();
        e.build_field(
            field,
            parts.map(|c| &c.pieces).unwrap_or(&Default::default()),
        );

        e
    }

    pub(super) fn step(&mut self, dt: f64, robot: &super::robot::RobotPhysics) {
        self.sim.integration_parameters.dt = dt;
        self.sim
            .step_with_events(&MaterialHooks(&robot.flex, &robot.rubber_bands), &());
    }

    pub(super) fn insert_piece(
        &mut self,
        p: &GamePieceSpec,
        material: &crate::field::setup::PieceMaterial,
    ) {
        let i = self.pieces.len();
        let body = if p.static_body {
            RigidBodyBuilder::fixed()
        } else {
            RigidBodyBuilder::dynamic()
        };
        let (handle, _) = self.sim.insert(
            body.pose(pose(p.pos_m, p.quat_xyzw))
                .linear_damping(0.12)
                .angular_damping(0.65),
            collider_material(
                p.collider(material),
                PIECE + i as u128,
                material.material,
                false,
            ),
        );
        self.pieces.push(handle);
    }

    fn build_field(&mut self, f: &FieldSpec, material: &crate::field::setup::PieceMaterial) {
        let [x, y] = f.half_extents_m;
        let (t, h) = (f.wall_thickness_m * 0.5, f.wall_height_m * 0.5);
        self.sim.insert_collider(
            collider_material(
                ColliderBuilder::cuboid(x + 2.0 * t, y + 2.0 * t, 0.05)
                    .translation(-Vector::Z * 0.05)
                    .restitution(f.floor_restitution),
                FLOOR,
                f.floor_material,
                false,
            ),
            None,
        );
        // Mount the hinges on the perimeter body. Linked parts do not
        // collide with their own support, but still contact robots and pieces.
        let ground = self.sim.insert_body(RigidBodyBuilder::fixed());
        for s in [-1.0, 1.0] {
            for (dx, dy, px, py) in [(x + 2.0 * t, t, 0.0, s * (y + t)), (t, y, s * (x + t), 0.0)] {
                self.sim.insert_collider(
                    collider_material(
                        ColliderBuilder::cuboid(dx, dy, h).translation(Vector::new(px, py, h)),
                        WALL,
                        f.wall_material,
                        false,
                    ),
                    Some(ground),
                );
            }
        }
        for (i, o) in f.static_obstacles.iter().enumerate() {
            self.sim.insert_collider(
                collider_material(
                    collider(&o.shape, pose(o.pos_m, o.quat_xyzw)).restitution(o.restitution),
                    OBSTACLE + i as u128,
                    o.material,
                    false,
                ),
                None,
            );
        }
        for (i, g) in f.goals.iter().enumerate() {
            for builder in g.colliders() {
                self.sim.insert_collider(
                    collider_material(
                        builder,
                        GOAL + i as u128,
                        crate::engineering::surfaces::GOAL,
                        false,
                    ),
                    None,
                );
            }
        }
        for (i, t) in f.toggles.iter().enumerate() {
            // The bar can touch its seats but is constrained to the slots
            // of the perimeter body. Keep the seats separate from that body.
            for seat in t.seats() {
                self.sim.insert_collider(
                    collider_material(seat, WALL, crate::engineering::surfaces::TOGGLE_SEAT, false),
                    None,
                );
            }
            let (body, shape, hinge) = t.builders();
            let (bar, _) = self.sim.insert(
                body,
                collider_material(
                    shape,
                    TOGGLE_BASE + i as u128,
                    crate::engineering::surfaces::TOGGLE,
                    false,
                ),
            );
            self.sim.insert_impulse_joint(ground, bar, hinge);
            self.toggles.push(bar);
        }
        for p in &f.pieces {
            self.insert_piece(p, material);
        }
    }
}

pub(super) fn unwrap(angle: f64, last: f64) -> f64 {
    last + (angle - last + PI).rem_euclid(TAU) - PI
}

pub(super) fn hinge_angle(q: Rotation, axis: Vector) -> f64 {
    let q = q.normalize();
    let v = Vector::new(q.x, q.y, q.z);
    let proj = v.dot(axis);
    2.0 * proj.atan2(q.w)
}

/// Extract intrinsic Z-Y-X `(yaw, pitch, roll)` from a Z-up quaternion.
pub(crate) fn quat_to_ypr(q: Rotation) -> (f64, f64, f64) {
    let q = q.normalize();
    let (x, y, z, w) = (q.x, q.y, q.z, q.w);
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    (yaw, pitch, roll)
}
