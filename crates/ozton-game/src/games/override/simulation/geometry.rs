//! Collision geometry used by the physical field.
use core::f64::consts::{FRAC_PI_4, PI};
use std::sync::OnceLock;

use rapier3d_f64::prelude::*;

use crate::{catalog::field, simulation::GoalSpec};

include!(concat!(env!("OUT_DIR"), "/goal_sections.rs"));

#[expect(
    clippy::expect_used,
    reason = "A degenerate wedge would leave a gap in the goal wall."
)]
fn housing() -> &'static [SharedShape] {
    static WALLS: OnceLock<Vec<SharedShape>> = OnceLock::new();
    WALLS.get_or_init(|| {
        GOAL_SECTIONS
            .iter()
            .zip(GOAL_SECTIONS.iter().cycle().skip(1))
            .map(|(&a, &b)| {
                let vertices: Vec<_> = a.iter().chain(b).copied().map(Vector::from).collect();
                SharedShape::convex_hull(&vertices).expect("solid goal sector")
            })
            .collect()
    })
}

impl GoalSpec {
    #[expect(
        clippy::expect_used,
        reason = "The stock goal base has positive thickness and width."
    )]
    pub(crate) fn stock_collider(&self) -> ColliderBuilder {
        // The three goals share one molded housing at different riser heights.
        let at = Pose::from_translation(Vector::Z * self.riser_m);
        let mut parts: Vec<_> = housing().iter().map(|wall| (at, wall.clone())).collect();
        // The bottom plate is elevated above the foot of the housing.
        let base = self.riser_m + GOAL_BASE_TOP_M;
        let half = self.housing_half_m;
        let corner = half * (PI / 8.).tan();
        let mut vertices = Vec::new();
        for z in [0., base] {
            for x in [-1., 1.] {
                for y in [-1., 1.] {
                    vertices.push(Vector::new(x * half, y * corner, z));
                    vertices.push(Vector::new(x * corner, y * half, z));
                }
            }
        }
        parts.push((
            Pose::IDENTITY,
            SharedShape::convex_hull(&vertices).expect("solid goal base"),
        ));
        let [x, y] = self.center_m;
        ColliderBuilder::compound(parts).translation(Vector::new(x, y, 0.))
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
