//! Synchronize the public simulator state from Rapier after each physics step.
use rapier3d_f64::prelude::Vector;

use super::{
    ChassisTruth, DynamicToggleState, JointStateSnapshot, PhysicsWorld,
    world::{OBSTACLE, ROBOT, TOGGLE_BASE, WALL, hinge_angle, quat_to_ypr, unwrap},
};
use crate::ToggleState;

// Active pairs include predictive contacts separated by a positive gap.
fn touching(pair: &rapier3d_f64::geometry::ContactPair) -> bool {
    pair.has_any_active_contact()
        && pair
            .manifolds()
            .iter()
            .any(|m| m.points.iter().any(|p| p.dist <= 0. || p.data.impulse > 0.))
}

impl PhysicsWorld {
    pub(super) fn initialize_state(&mut self) {
        self.pieces = self
            .field_spec
            .pieces
            .iter()
            .enumerate()
            .map(|(id, p)| p.state(id))
            .collect();

        self.toggles = self
            .field_spec
            .toggles
            .iter()
            .map(|t| DynamicToggleState {
                id: t.id.clone(),
                quadrant: t.quadrant.clone(),
                state: t.initial_state,
                angle_rad: t.initial_state.angle(),
                angular_speed_radps: 0.,
                axle_offset_m: [0.; 3],
                axle_speed_mps: 0.,
                touched_by_robot: false,
            })
            .collect();

        self.joints = self
            .robot
            .joints
            .iter()
            .map(|j| JointStateSnapshot {
                id: j.id.clone(),
                position: j.home_position,
                velocity: 0.0,
                is_prismatic: false,
            })
            .collect();

        self.robot_physics.sensors = super::sensors::Sampling::new(self, self.seed);
        self.read_chassis();
        self.read_field();
        self.read_joints();
        self.reset_judging();
    }

    pub(super) fn read_chassis(&mut self) {
        let body = &self.engine.sim.bodies[self.robot_physics.chassis];
        let p = body.position();
        // Rapier stores center-of-mass velocity. Sensors and truth use the tracking origin.
        let linvel = body.velocity_at_point(p.translation);
        let angvel = body.angvel();

        let (yaw, pitch, roll) = quat_to_ypr(p.rotation);
        let heading = unwrap(yaw, self.chassis.heading_rad);
        let (s, c) = heading.sin_cos();
        let v_right = linvel.x * c + linvel.y * s;
        let v_fwd = -linvel.x * s + linvel.y * c;

        // Detect hard structural contacts (walls/goals) and perimeter contact across all robot bodies.
        let mut colliding = false;
        let mut touching_perimeter = false;
        for &rb_h in self.robot_physics.links.values() {
            for &c_handle in self.engine.sim.bodies[rb_h].colliders() {
                for pair in self.engine.sim.narrow_phase.contact_pairs_with(c_handle) {
                    if !touching(pair) {
                        continue;
                    }
                    let other = if pair.collider1 == c_handle {
                        pair.collider2
                    } else {
                        pair.collider1
                    };
                    if let Some(col) = self.engine.sim.colliders.get(other) {
                        match super::contact_materials::tag(col) {
                            WALL => {
                                colliding = true;
                                touching_perimeter = true;
                            }
                            OBSTACLE..TOGGLE_BASE => {
                                colliding = true;
                            }
                            _ => {}
                        }
                    }
                }
            }
        }

        self.chassis = ChassisTruth {
            x_m: p.translation.x,
            y_m: p.translation.y,
            z_m: p.translation.z,
            heading_rad: heading,
            pitch_rad: pitch,
            roll_rad: roll,
            quat_xyzw: p.rotation.to_array(),
            vx_world_mps: linvel.x,
            vy_world_mps: linvel.y,
            vz_world_mps: linvel.z,
            v_right_mps: v_right,
            v_fwd_mps: v_fwd,
            omega_radps: angvel.z,
            slip_left_mps: self.robot_physics.slip_left_mps,
            slip_right_mps: self.robot_physics.slip_right_mps,
            colliding,
            touching_perimeter,
        };
    }

    pub(super) fn read_field(&mut self) {
        // Sync dynamic field pieces from Rapier bodies.
        for (i, piece) in self.pieces.iter_mut().enumerate() {
            let Some(&handle) = self.engine.pieces.get(i) else {
                continue;
            };
            let Some(rb) = self.engine.sim.bodies.get(handle) else {
                continue;
            };
            let pos = rb.position();
            let lv = rb.linvel();
            let av = rb.angvel();
            piece.pos_m = [pos.translation.x, pos.translation.y, pos.translation.z];
            piece.quat_xyzw = pos.rotation.to_array();
            piece.vel_mps = [lv.x, lv.y, lv.z];
            piece.angvel_radps = [av.x, av.y, av.z];
            let disp =
                (piece.pos_m[0] - piece.init_pos_m[0]).hypot(piece.pos_m[1] - piece.init_pos_m[1]);
            piece.moved = !piece.static_body && disp > 0.015;
            piece.captured_by = None;
        }

        // Sync toggles from Rapier bodies & check robot contact.
        for (i, tog_state) in self.toggles.iter_mut().enumerate() {
            let Some(&handle) = self.engine.toggles.get(i) else {
                continue;
            };
            let Some(rb) = self.engine.sim.bodies.get(handle) else {
                continue;
            };
            let axis = Vector::from(self.field_spec.toggles[i].hinge_axis).normalize_or(Vector::X);
            let angle = hinge_angle(rb.position().rotation, axis);
            let angle = angle.sin().atan2(angle.cos());
            tog_state.angle_rad = angle;
            tog_state.angular_speed_radps = rb.angvel().dot(axis);
            let center = Vector::from(self.field_spec.toggles[i].center_m);
            tog_state.axle_offset_m = (rb.translation() - center).to_array();
            tog_state.axle_speed_mps = rb.linvel().length();
            tog_state.state = ToggleState::nearest(angle);
            let mut touched = false;
            for &ch in rb.colliders() {
                for pair in self.engine.sim.narrow_phase.contact_pairs_with(ch) {
                    if !touching(pair) {
                        continue;
                    }
                    let other = if pair.collider1 == ch {
                        pair.collider2
                    } else {
                        pair.collider1
                    };
                    if self
                        .engine
                        .sim
                        .colliders
                        .get(other)
                        .is_some_and(|c| super::contact_materials::tag(c) == ROBOT)
                    {
                        touched = true;
                        break;
                    }
                }
            }
            tog_state.touched_by_robot = touched;
        }
    }

    pub(super) fn read_joints(&mut self) {
        let robot = &mut self.robot_physics;
        self.joints
            .resize_with(robot.hinges.len(), Default::default);
        for (i, hinge) in robot.hinges.iter().enumerate() {
            let (position, velocity) = if let Some(h) = hinge {
                let parent = &self.engine.sim.bodies[h.parent];
                let child = &self.engine.sim.bodies[h.child];
                let inverse = parent.position().rotation.inverse();
                let rel = inverse * child.position().rotation * h.inverse_reference;
                let angular = inverse * (child.angvel() - parent.angvel());
                (
                    unwrap(hinge_angle(rel, h.axis), robot.joint_positions[i]),
                    angular.dot(h.axis),
                )
            } else {
                (0., 0.)
            };
            robot.joint_positions[i] = position;
            let joint = &mut self.joints[i];
            joint.position = position;
            joint.velocity = velocity;
            joint.is_prismatic = false;
        }
        self.sync_mechanical_encoders();
    }
}
