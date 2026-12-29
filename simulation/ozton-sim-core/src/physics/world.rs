//! Rapier 3D field construction in a Z-up field frame.

use core::f64::consts::{PI, TAU};

pub(super) use ozton_physics::GRAVITY as G;
use rapier3d_f64::prelude::*;

use super::{
    FieldSpec,
    contact_materials::{MaterialHooks, collider_material},
};
use crate::GamePieceSpec;

pub(crate) fn integration_parameters() -> IntegrationParameters {
    // Rapier pads each broad-phase bound by 4% of the characteristic length.
    // Use a one-inch part (1 mm padding) to limit refits and candidate pairs.
    // Positions, predictive contacts and velocity limits stay in SI units.
    const PART_LENGTH_M: f64 = 0.0254;
    let mut parameters = IntegrationParameters {
        length_unit: PART_LENGTH_M,
        dt: super::PHYSICS_TICK.as_secs_f64(),
        num_solver_iterations: crate::spec::SolverQuality::default().iterations(),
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
pub(super) use crate::field::fixtures::{FLOOR, GOAL, OBSTACLE, PIECE, TOGGLE_BASE, WALL};

/// The shared field, game pieces, and Rapier solver. Robot handles live in each robot binding.
#[derive(Default)]
pub(super) struct PhysicsScene {
    pub sim: rapier3d_f64::prelude::PhysicsWorld,
    pub pieces: Vec<RigidBodyHandle>,
    pub pending_dt_s: f64,
    bounds: super::bounds::Bounds,
    pub toggles: Vec<RigidBodyHandle>,
}

pub(crate) use ozton_physics::{collider, pose};

impl PhysicsScene {
    pub fn new(field: &FieldSpec, parts: Option<&crate::field::setup::FieldComponents>) -> Self {
        let mut e = Self::default();
        e.sim.gravity = -Vector::Z * G;
        e.sim.integration_parameters = integration_parameters();
        e.toggles = field.install_fixtures(&mut e.sim, |builder, id, surface| {
            collider_material(builder, id, surface, false)
        });
        let default_material = Default::default();
        let material = parts.map(|c| &c.pieces).unwrap_or(&default_material);
        for piece in &field.pieces {
            e.insert_piece(piece, material);
        }
        e
    }

    pub(super) fn step(&mut self, dt: f64, robot: &super::robot::RobotPhysics) {
        self.bounds.update(&self.sim, robot, dt);
        self.sim.integration_parameters.dt = dt;
        self.sim.step_with_events(
            &MaterialHooks {
                robot,
                dt,
                bounds: &self.bounds,
            },
            &(),
        );
    }

    pub(super) fn insert_piece(
        &mut self,
        p: &GamePieceSpec,
        material: &crate::field::setup::PieceMaterial,
    ) {
        let i = self.pieces.len();
        let (handle, _) = self.sim.insert(
            p.body(),
            collider_material(
                p.collider(material),
                PIECE + i as u128,
                material.material,
                false,
            ),
        );
        self.pieces.push(handle);
    }
}

pub(super) fn unwrap(angle: f64, last: f64) -> f64 {
    last + (angle - last + PI).rem_euclid(TAU) - PI
}

pub(super) use ozton_physics::hinge_angle;

/// Extract intrinsic Z-Y-X `(yaw, pitch, roll)` from a Z-up quaternion.
pub(crate) fn quat_to_ypr(q: Rotation) -> (f64, f64, f64) {
    let q = q.normalize();
    let (x, y, z, w) = (q.x, q.y, q.z, q.w);
    let yaw = libm::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = libm::asin(sinp);
    let roll = libm::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    (yaw, pitch, roll)
}
