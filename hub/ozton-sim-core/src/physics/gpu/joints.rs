//! Generate scalar Jacobians for Ozton's hinges, sliding axles and carriages.
use rapier3d_f64::prelude::{PhysicsWorld as Scene, *};

use super::constraints::System;
use crate::physics::world::{hinge_angle, unwrap};

const UNBOUNDED: f64 = f32::MAX as f64;

impl System {
    pub fn joints(&mut self, sim: &Scene) -> Result<(), String> {
        let dt = sim.integration_parameters.dt;
        for (_, joint) in sim.impulse_joints.iter() {
            let data = &joint.data;
            if !data.is_enabled() {
                continue;
            }
            if !data.coupled_axes.is_empty() {
                return Err("GPU physics does not support coupled joint axes".into());
            }
            let handles = [joint.body1(), joint.body2()];
            let [a, b] = handles.map(|h| &sim.bodies[h]);
            let bodies = [Some(a), Some(b)];
            let frame = *a.position() * data.local_frame1;
            let other = *b.position() * data.local_frame2;
            let delta = other.translation - frame.translation;
            let rel = frame.rotation.inverse() * other.rotation;
            // Remove free hinge twist before computing the swing correction.
            let swing = if !data.locked_axes.contains(JointAxesMask::ANG_X) {
                Rotation::from_rotation_arc(Vector::X, rel * Vector::X)
            } else {
                rel
            };
            let rotation_error = swing.to_scaled_axis();
            let first = self.rows.len();
            for i in 0..6 {
                let mask = JointAxesMask::from_bits_retain(1 << i);
                let local = [Vector::X, Vector::Y, Vector::Z][i % 3];
                let axis = frame.rotation * local;
                let (linear, angular, position) = if i < 3 {
                    // The axis rotates with A, so both lever arms end at B's anchor.
                    let arms =
                        [a, b].map(|rb| (other.translation - rb.center_of_mass()).cross(axis));
                    (axis, arms, delta.dot(axis))
                } else {
                    let angle = if data.limit_axes.contains(mask) {
                        let limits = data.limits[i];
                        unwrap(hinge_angle(rel, local), (limits.min + limits.max) * 0.5)
                    } else {
                        rotation_error.dot(local)
                    };
                    (Vector::ZERO, [axis; 2], angle)
                };
                if data.locked_axes.contains(mask) {
                    let target = -position * data.softness.erp_inv_dt(dt);
                    self.row(bodies, linear, angular, target, [-UNBOUNDED, UNBOUNDED], 0.);
                    continue;
                }
                if data.motor_axes.contains(mask) {
                    let motor = data.motors[i];
                    if motor.model != MotorModel::AccelerationBased {
                        return Err("GPU physics requires acceleration-based joint motors".into());
                    }
                    let speed = (b.linvel() - a.linvel()).dot(linear) + b.angvel().dot(angular[1])
                        - a.angvel().dot(angular[0]);
                    let acceleration = motor.stiffness * (motor.target_pos - position)
                        + motor.damping * (motor.target_vel - speed);
                    let target = speed
                        + dt * acceleration / (1. + dt * (motor.damping + dt * motor.stiffness));
                    let bound = (motor.max_force * dt).min(UNBOUNDED);
                    self.row(bodies, linear, angular, target, [-bound, bound], 0.);
                }
                if data.limit_axes.contains(mask) {
                    let limit = data.limits[i];
                    if i >= 3 && limit.max - limit.min >= std::f64::consts::TAU {
                        continue;
                    }
                    self.row(
                        bodies,
                        linear,
                        angular,
                        (limit.min - position) / dt,
                        [0., UNBOUNDED],
                        0.,
                    );
                    self.row(
                        bodies,
                        linear,
                        angular,
                        (limit.max - position) / dt,
                        [-UNBOUNDED, 0.],
                        0.,
                    );
                }
            }
            self.block(handles.map(Some), first);
        }
        Ok(())
    }
}
