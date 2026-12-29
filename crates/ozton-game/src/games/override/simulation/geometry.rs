//! Collision geometry used by the physical field.
use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use rapier3d_f64::prelude::*;

use super::cad;
use crate::{
    catalog::{field, stack},
    simulation::{GamePieceKind, GamePieceSpec, GoalSpec},
};

impl GoalSpec {
    pub(crate) fn cad_collider(&self) -> ColliderBuilder {
        let mesh = if self.quadrant.is_none() {
            &cad::GOAL_TALL
        } else if self.alliance.is_some() {
            &cad::GOAL_ALLIANCE
        } else {
            &cad::GOAL_SHORT
        };
        let [x, y] = self.center_m;
        ColliderBuilder::new(mesh.shape(Vector::ONE)).translation(Vector::new(x, y, 0.))
    }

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
                    Rotation::from_rotation_z(f64::from(i) * FRAC_PI_4),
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
    pub fn body(&self) -> RigidBodyBuilder {
        let body = if self.static_body {
            RigidBodyBuilder::fixed()
        } else {
            RigidBodyBuilder::dynamic()
        };
        body.pose(ozton_rigid_body::pose(self.pos_m, self.quat_xyzw))
            .linear_damping(0.12)
            .angular_damping(0.65)
    }

    pub fn collider(
        &self,
        material: &crate::simulation::field::setup::PieceMaterial,
    ) -> ColliderBuilder {
        self.shape
            .as_ref()
            .map_or_else(
                || self.default_collider(),
                |shape| ozton_rigid_body::collider(shape, Pose::IDENTITY),
            )
            .mass(self.mass_kg)
            .restitution(material.restitution)
    }

    pub(super) fn default_collider(&self) -> ColliderBuilder {
        let (mesh, radius, half) = match self.kind {
            GamePieceKind::Cup => (&cad::CUP, stack::CUP_RADIUS_M, stack::CUP_HALF_LENGTH_M),
            GamePieceKind::Pin => (&cad::PIN, stack::PIN_RADIUS_M, stack::PIN_HALF_LENGTH_M),
            GamePieceKind::Custom(_) => {
                return ColliderBuilder::cylinder(self.half_len_m, self.radius_m).position(
                    Pose::from_parts(Vector::ZERO, Rotation::from_rotation_x(FRAC_PI_2)),
                );
            }
        };
        let radial = self.radius_m / radius;
        ColliderBuilder::new(mesh.shape(Vector::new(radial, radial, self.half_len_m / half)))
    }
}
