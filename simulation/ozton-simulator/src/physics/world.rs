//! Rapier 3D field construction in a Z-up field frame.

use core::f64::consts::{PI, TAU};

pub(super) use ozton_rigid_body::GRAVITY as G;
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
        num_solver_iterations: 8,
        // Settle opposing edges of thin faces within each solver substep.
        num_internal_pgs_iterations: 2,
        contact_recycling: true,
        contact_clustering: true,
        warmstart_joints: false,
        num_internal_stabilization_iterations: 1,
        normalized_allowed_linear_error: super::CONTACT_TOLERANCE_M / PART_LENGTH_M,
        normalized_prediction_distance: 0.002 / PART_LENGTH_M,
        ..Default::default()
    };
    parameters.normalized_max_corrective_velocity /= PART_LENGTH_M;
    parameters.normalized_max_linear_velocity /= PART_LENGTH_M;
    parameters.soft_bodies.recovery.recovery_pace /= PART_LENGTH_M;
    // Overdamped contacts can compress past the center of a thin wall under
    // sustained load. Keep moving parts critically damped at both cadences.
    const CONTACT_HZ: f64 = 200.0;
    parameters.contact_softness.natural_frequency = CONTACT_HZ;
    parameters.contact_softness.damping_ratio = 1.0;
    parameters.static_contact_softness.natural_frequency = CONTACT_HZ;
    parameters
}

pub(super) const ROBOT: u128 = 1;
pub(super) use crate::field::fixtures::{FLOOR, GOAL, OBSTACLE, PIECE, TOGGLE_BASE, WALL};

/// The shared field, game pieces, and Rapier solver. Robot handles live in each robot binding.
#[derive(Default)]
pub(super) struct PhysicsScene {
    pub sim: rapier3d_f64::prelude::PhysicsWorld,
    pub pieces: Vec<RigidBodyHandle>,
    pub(super) grab: Option<super::piece_drag::Grab>,
    pub pending_dt_s: f64,
    pub ccd_prediction: f64,
    pub contacts_initialized: bool,
    pub(super) bounds: super::bounds::Bounds,
    pub(super) structures: Vec<(ColliderHandle, u128)>,
    pub toggles: Vec<RigidBodyHandle>,
}

pub(crate) use ozton_rigid_body::{collider, pose};

impl PhysicsScene {
    pub fn new(field: &FieldSpec, parts: Option<&crate::field::setup::FieldComponents>) -> Self {
        let mut e = Self::default();
        e.sim.gravity = -Vector::Z * G;
        e.sim.integration_parameters = integration_parameters();
        e.toggles = field.install_fixtures(&mut e.sim, |builder, id, surface| {
            collider_material(builder, id, surface, false)
        });
        // Read structural contacts from the field side. These handles survive robot respawns.
        e.structures = e
            .sim
            .colliders
            .iter()
            .filter_map(|(h, c)| {
                let id = super::contact_materials::tag(c);
                matches!(id, WALL | OBSTACLE..TOGGLE_BASE).then_some((h, id))
            })
            .collect();
        let default_material = Default::default();
        let material = parts.map(|c| &c.pieces).unwrap_or(&default_material);
        for piece in &field.pieces {
            e.insert_piece(piece, material);
        }
        e
    }

    pub(super) fn step(
        &mut self,
        dt: f64,
        robot: &super::robot::RobotPhysics,
        parts: Option<&crate::field::setup::FieldComponents>,
        params: &crate::PhysicsParams,
    ) {
        self.bounds.update(&self.sim, robot, dt);
        self.sim.integration_parameters.dt = dt;
        self.sim.step_with_events(
            &MaterialHooks {
                robot,
                dt,
                bounds: &self.bounds,
                parts,
                params,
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
        let body = &mut self.sim.bodies[handle];
        body.set_soft_ccd_prediction(self.ccd_prediction);
        // Keep Rapier's motion threshold and island wake-up rules. For loose
        // pieces, observe rest for the time it takes to traverse one contact
        // tolerance at the nominal sleep speed. Both values use length units.
        let activation = body.activation_mut();
        if activation.normalized_linear_threshold > 0. {
            let tolerance = self
                .sim
                .integration_parameters
                .normalized_allowed_linear_error;
            activation.time_until_sleep = activation
                .time_until_sleep
                .min(tolerance / activation.normalized_linear_threshold);
        }
        self.pieces.push(handle);
    }
}

pub(super) fn unwrap(angle: f64, last: f64) -> f64 {
    last + (angle - last + PI).rem_euclid(TAU) - PI
}

pub(super) use ozton_rigid_body::{hinge_angle, quat_to_ypr};
