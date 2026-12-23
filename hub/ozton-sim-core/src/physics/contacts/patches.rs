//! Stream the impulse-weighted wheel patches in Rapier's manifold order.
//! The geometry is immutable throughout traction, only body velocities change.
use rapier3d_f64::prelude::*;

use crate::{
    FrictionPair,
    field::CompetitionField,
    friction_between,
    physics::{
        contact_materials::{is_wheel, material, tag},
        world::FLOOR,
    },
};

pub(super) struct Patch {
    pub other_body_h: Option<RigidBodyHandle>,
    pub n: Vector,
    pub p_world: Vector,
    pub traction_load: f64,
    pub floor_load: f64,
    pub friction: FrictionPair,
}

pub(super) fn patches(
    handle: ColliderHandle,
    colliders: &ColliderSet,
    narrow_phase: &NarrowPhase,
    field: &dyn CompetitionField,
) -> impl Iterator<Item = Patch> {
    let wheel = &colliders[handle];
    let wheel_col_pose = *wheel.position();
    let wheel_material = material(wheel);
    narrow_phase
        .contact_pairs_with(handle)
        .filter(|pair| pair.has_any_active_contact())
        .filter_map(move |pair| {
            let is_c1 = pair.collider1 == handle;
            let other = &colliders[if is_c1 {
                pair.collider2
            } else {
                pair.collider1
            }];
            (!is_wheel(other)).then_some((pair, is_c1, other))
        })
        .flat_map(move |(pair, is_c1, other)| {
            let other_body_h = other.parent();
            let is_floor = tag(other) == FLOOR;
            let friction = friction_between(wheel_material, material(other));
            pair.manifolds().iter().filter_map(move |manifold| {
                let mut j_n_sum = 0.0;
                let mut p_weighted = Vector::ZERO;
                for pt in &manifold.points {
                    let imp = pt.data.impulse.max(0.0);
                    if imp > 1e-12 {
                        let lp = if is_c1 { pt.local_p1 } else { pt.local_p2 };
                        let pw = wheel_col_pose.transform_point(lp);
                        j_n_sum += imp;
                        p_weighted += pw * imp;
                    }
                }
                if j_n_sum <= 1e-10 {
                    return None;
                }
                let p_world = p_weighted / j_n_sum;
                let n = if is_c1 {
                    -manifold.data.normal
                } else {
                    manifold.data.normal
                }
                .normalize_or(Vector::Z);
                let grip = if is_floor {
                    field
                        .components()
                        .map_or(1., |c| c.grip(p_world.x, p_world.y))
                } else {
                    1.
                };
                let traction_load = j_n_sum * grip.max(0.);
                let floor_load = if is_floor { j_n_sum } else { 0. };

                Some(Patch {
                    other_body_h,
                    n,
                    p_world,
                    traction_load,
                    floor_load,
                    friction,
                })
            })
        })
}
