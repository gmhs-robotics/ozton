//! Rapier resolves normal support and ordinary rigid wheel friction.
//! Only the transverse roller degree of freedom needs a directional impulse.
//! All wheels report slip and apply rolling resistance on loaded patches.

use rapier3d_f64::prelude::*;

mod patches {
    //! Stream the impulse-weighted wheel patches in Rapier's manifold order.
    //! The geometry is immutable throughout traction, only body velocities change.
    use rapier3d_f64::prelude::*;

    use crate::{
        FrictionPair,
        field::CompetitionField,
        physics::{
            contact_materials::{is_wheel, tag, tire_friction},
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
        grip_scale: f64,
    ) -> impl Iterator<Item = Patch> {
        let wheel = &colliders[handle];
        let wheel_col_pose = *wheel.position();
        crate::physics::contact_materials::active_contacts(narrow_phase, handle)
            .filter_map(move |(pair, handle, first)| {
                let other = &colliders[handle];
                (!is_wheel(other)).then_some((pair, first, other))
            })
            .flat_map(move |(pair, is_c1, other)| {
                let other_body_h = other.parent();
                let is_floor = tag(other) == FLOOR;
                let friction = tire_friction(wheel, other, grip_scale);
                pair.solver_manifolds().iter().filter_map(move |manifold| {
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
}

use patches::{Patch, patches};

use super::PhysicsWorld;

#[derive(Debug)]
pub(super) struct AnisotropicCollider {
    pub collider: ColliderHandle,
    pub body: RigidBodyHandle,
    pub rollers: Option<crate::components::wheel::omni::RollerBank>,
    pub wheel: crate::components::wheel::Wheel,
    pub spin_axis_local: Vector,
    pub last_slip_mps: f64,
}

impl PhysicsWorld {
    /// Solve anisotropic wheel & omniwheel roller contacts directly on Rapier's active manifolds.
    pub(super) fn step_contact_surfaces(&mut self, dt: f64) {
        let params = self.robot.physics;
        let fidelity = params.fidelity;
        let ch_pose = *self.engine.sim.bodies[self.robot_physics.chassis].position();
        let mut slip_l = 0.0_f64;
        let mut slip_r = 0.0_f64;

        for entry in &mut self.robot_physics.wheel_colliders {
            if let Some(bank) = &mut entry.rollers {
                bank.coast(entry.wheel.drag(&params), dt);
            }
            let Some(wheel_col) = self.engine.sim.colliders.get(entry.collider) else {
                continue;
            };
            let wheel_col_pose = *wheel_col.position();
            let wheel_rb = &self.engine.sim.bodies[entry.body];
            let wheel_pose = *wheel_rb.position();
            let wheel_com = wheel_rb.center_of_mass();

            let wheel_rot = wheel_pose.rotation;
            let a_world = (wheel_rot * entry.spin_axis_local).normalize_or(Vector::X);

            let wheel_ii = wheel_rb.mass_properties().effective_world_inv_inertia;
            let inv_i_body_ax = (wheel_ii * a_world).dot(a_world);
            let mut max_wheel_slip = 0.0_f64;
            for Patch {
                other_body_h,
                n,
                p_world,
                traction_load,
                floor_load,
                friction,
            } in patches(
                entry.collider,
                &self.engine.sim.colliders,
                &self.engine.sim.narrow_phase,
                self.field_impl.as_ref(),
                entry.wheel.foam_grip_scale.unwrap_or(1.),
            ) {
                let bodies = &self.engine.sim.bodies;
                let wheel = &bodies[entry.body];
                let other = other_body_h.map(|h| &bodies[h]);
                let v_rel = wheel.velocity_at_point(p_world)
                    - other.map_or(Vector::ZERO, |b| b.velocity_at_point(p_world));
                let a_proj = a_world - n * a_world.dot(n);
                let a_proj_len = a_proj.length();

                let r_w = p_world - wheel_com;
                // Rapier has already solved the hinges. Until the next solve the
                // impulse acts on the two free bodies, including off-axis rotation.
                let eff_k = |u: Vector| {
                    let inverse_mass =
                        |b: &RigidBody| ozton_rigid_body::point_inverse_mass(b, p_world, u);
                    (inverse_mass(wheel) + other.map_or(0., inverse_mass)).max(1e-6)
                };
                let other_is_dynamic = other.is_some_and(RigidBody::is_dynamic);

                let slip = v_rel.dot(a_proj.cross(n).normalize_or_zero());
                max_wheel_slip = max_wheel_slip.max(slip.abs());
                if a_proj_len < 1e-4 {
                    continue;
                }
                let lateral = -a_proj / a_proj_len;
                let j_tan = if let Some(bank) = &mut entry.rollers {
                    // The wheel cylinder's axis is local Y in Rapier.
                    let radial = wheel_col_pose.rotation.inverse() * -n;
                    let roller = bank.contact(libm::atan2(radial.z, radial.x));
                    lateral
                        * roller.impulse(
                            entry.wheel,
                            v_rel.dot(lateral),
                            eff_k(lateral),
                            traction_load,
                            friction,
                            fidelity.drag_and_stiction,
                        )
                } else {
                    Vector::ZERO
                };

                if j_tan.length_squared() > 1e-18 {
                    let wb_mut = &mut self.engine.sim.bodies[entry.body];
                    wb_mut.apply_impulse_at_point(j_tan, p_world, true);

                    if other_is_dynamic && let Some(oh) = other_body_h {
                        self.engine.sim.bodies[oh].apply_impulse_at_point(-j_tan, p_world, true);
                    }
                }
                if floor_load > 0. {
                    let wb = &mut self.engine.sim.bodies[entry.body];
                    let radius = r_w.cross(n.cross(a_proj / a_proj_len)).dot(a_world).abs();
                    let j = entry.wheel.rolling_impulse(
                        &params,
                        floor_load,
                        radius,
                        wb.angvel().dot(a_world),
                        inv_i_body_ax,
                    );
                    if j != 0. {
                        wb.apply_torque_impulse(a_world * j, true);
                    }
                }
            }
            entry.last_slip_mps = max_wheel_slip;
            if ch_pose.inverse_transform_point(wheel_com).x < 0.0 {
                slip_l = slip_l.max(max_wheel_slip);
            } else {
                slip_r = slip_r.max(max_wheel_slip);
            }
        }

        self.robot_physics.slip_left_mps = slip_l;
        self.robot_physics.slip_right_mps = slip_r;
    }
}
