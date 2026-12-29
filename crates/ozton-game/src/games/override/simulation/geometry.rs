//! Collision geometry used by the physical field.
use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use rapier3d_f64::prelude::*;

use crate::{
    catalog::{field, stack},
    simulation::{GamePieceKind, GamePieceSpec, GoalSpec},
};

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

#[expect(
    clippy::expect_used,
    reason = "A degenerate CAD hull violates the field model. Substituting a solid proxy changes contact and scoring."
)]
fn pin_shape(radial: f64, axial: f64) -> SharedShape {
    let sections = stack::PIN_HULLS.iter().map(|section| {
        let vertices: Vec<_> = section
            .iter()
            .map(|&[x, y, z]| Vector::new(x * radial, y * radial, z * axial))
            .collect();
        (
            Pose::IDENTITY,
            SharedShape::convex_hull(&vertices).expect("nondegenerate CAD pin section"),
        )
    });
    SharedShape::compound(sections.collect())
}

// The pin nests from either end. A single convex hull would seal the openings.
// Approximate the taper with wedges between the wall section and the thin lip.
#[expect(
    clippy::expect_used,
    reason = "Omitting a degenerate wall wedge would let pieces escape the cup."
)]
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
