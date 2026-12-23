//! Rapier 3D field construction and state synchronization (Z-up field frame).

use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use rapier3d_f64::prelude::*;

use super::{
    ChassisTruth, DynamicPieceState, DynamicToggleState, FieldSpec, JointStateSnapshot,
    PhysicsWorld,
};
use crate::{ColliderShape, GamePieceKind, GamePieceSpec, JointKind, ToggleState};

pub(super) const G: f64 = 9.80665;
pub(super) const SEAT: f64 = 25_f64.to_radians();
pub(super) const ROBOT: u128 = 1;
pub(super) const FLOOR: u128 = 2;
pub(super) const WALL: u128 = 3;
pub(super) const GOAL: u128 = 4;
pub(super) const TOGGLE_BASE: u128 = 50;
pub(super) const PIECE: u128 = 100;

/// The shared field, game pieces, and Rapier solver. Robot handles live in each robot binding.
#[derive(Default)]
pub(super) struct PhysicsScene {
    pub sim: rapier3d_f64::prelude::PhysicsWorld,
    pub pieces: Vec<RigidBodyHandle>,
    pub nests: Vec<Option<ImpulseJointHandle>>,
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

pub(super) fn collider(shape: &ColliderShape, mut at: Pose) -> ColliderBuilder {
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
                    Rotation::from_rotation_z(i as f64 * FRAC_PI_4),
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

fn piece_collider(
    p: &GamePieceSpec,
    material: &crate::field::setup::PieceMaterial,
) -> ColliderBuilder {
    let z_up = Rotation::from_rotation_x(FRAC_PI_2);
    let cylinder = |h, r| {
        (
            Pose::from_parts(Vector::ZERO, z_up),
            SharedShape::cylinder(h, r),
        )
    };
    let (h, r) = (p.half_len_m, p.radius_m);
    match p.kind {
        GamePieceKind::Cup => {
            // Hollow double-sided hexagonal rim + central divider (fast narrowphase & true pin nesting).
            let mut shapes = vec![cylinder(0.002, r * 0.9)];
            for i in 0..6 {
                let q = Rotation::from_rotation_z(i as f64 * TAU / 6.0);
                shapes.push((
                    Pose::from_parts(q * Vector::X * (r * 0.9), q),
                    SharedShape::cuboid(r * 0.11, r * 0.48, h),
                ));
            }
            ColliderBuilder::compound(shapes)
        }
        GamePieceKind::Pin => {
            ColliderBuilder::compound(vec![cylinder(h, r), cylinder(0.002, r * 1.95)])
        }
        _ => ColliderBuilder::cylinder(h, r).position(Pose::from_parts(Vector::ZERO, z_up)),
    }
    .mass(p.mass_kg)
    .friction(material.friction)
    .restitution(material.restitution)
}

impl PhysicsScene {
    pub fn new(field: &FieldSpec, parts: Option<&crate::field::setup::FieldComponents>) -> Self {
        let mut e = Self::default();
        e.sim.gravity = -Vector::Z * G;
        e.sim.integration_parameters.num_solver_iterations = 8;
        e.build_field(
            field,
            parts.map(|c| &c.pieces).unwrap_or(&Default::default()),
        );

        e
    }

    pub(super) fn step(&mut self, dt: f64) {
        self.sim.integration_parameters.dt = dt;
        self.sim.step();
    }

    fn build_field(&mut self, f: &FieldSpec, material: &crate::field::setup::PieceMaterial) {
        let [x, y] = f.half_extents_m;
        let (t, h) = (f.wall_thickness_m * 0.5, f.wall_height_m * 0.5);
        self.sim.insert_collider(
            ColliderBuilder::cuboid(x + 2.0 * t, y + 2.0 * t, 0.05)
                .translation(-Vector::Z * 0.05)
                .friction(f.floor_friction)
                .restitution(f.floor_restitution)
                .user_data(FLOOR),
            None,
        );
        for s in [-1.0, 1.0] {
            for (dx, dy, px, py) in [(x + 2.0 * t, t, 0.0, s * (y + t)), (t, y, s * (x + t), 0.0)] {
                self.sim.insert_collider(
                    ColliderBuilder::cuboid(dx, dy, h)
                        .translation(Vector::new(px, py, h))
                        .user_data(WALL),
                    None,
                );
            }
        }
        for o in &f.static_obstacles {
            self.sim.insert_collider(
                collider(&o.shape, pose(o.pos_m, o.quat_xyzw))
                    .friction(o.friction)
                    .restitution(o.restitution)
                    .user_data(GOAL),
                None,
            );
        }
        for g in &f.goals {
            let [gx, gy] = g.center_m;
            let base = g.riser_m + 0.002;
            self.sim.insert_collider(
                ring(0.0, g.housing_half_m, base * 0.5)
                    .translation(Vector::new(gx, gy, base * 0.5))
                    .user_data(GOAL),
                None,
            );
            self.sim.insert_collider(
                ring(g.opening_radius_m, g.upper_half_m, (g.top_m - base) * 0.5)
                    .translation(Vector::new(gx, gy, (g.top_m + base) * 0.5))
                    .user_data(GOAL),
                None,
            );
        }
        let ground = self.sim.insert_body(RigidBodyBuilder::fixed());
        for (i, t) in f.toggles.iter().enumerate() {
            let axis = Vector::from(t.hinge_axis).normalize_or(Vector::X);
            let center = Vector::from(t.center_m);
            let angle = seat_angle(t.initial_state);
            let q = Rotation::from_rotation_arc(Vector::X, axis);
            let (bar, _) = self.sim.insert(
                RigidBodyBuilder::dynamic()
                    .pose(Pose::from_parts(
                        center,
                        Rotation::from_axis_angle(axis, angle),
                    ))
                    .angular_damping(1.2),
                ColliderBuilder::cuboid(
                    t.length_m * 0.5,
                    t.face_width_m * 0.5,
                    t.face_width_m * 0.36,
                )
                .position(Pose::from_parts(Vector::ZERO, q))
                .mass(0.36)
                .user_data(TOGGLE_BASE + i as u128),
            );
            self.sim.insert_impulse_joint(
                ground,
                bar,
                RevoluteJointBuilder::new(axis)
                    .local_anchor1(center)
                    .limits([-SEAT, SEAT]),
            );
            self.toggles.push(bar);
        }
        for (i, p) in f.pieces.iter().enumerate() {
            let body = if p.static_body {
                RigidBodyBuilder::fixed()
            } else {
                RigidBodyBuilder::dynamic()
            };
            let (handle, _) = self.sim.insert(
                body.pose(pose(p.pos_m, p.quat_xyzw))
                    .linear_damping(0.12)
                    .angular_damping(0.65),
                piece_collider(p, material).user_data(PIECE + i as u128),
            );
            self.pieces.push(handle);
        }
        for (i, p) in f.pieces.iter().enumerate() {
            self.nests.push(p.nested_in.and_then(|parent| {
                let &a = self.pieces.get(parent)?;
                let b = self.pieces[i];
                let relative =
                    self.sim.bodies[a].position().inverse() * *self.sim.bodies[b].position();
                Some(
                    self.sim.insert_impulse_joint(
                        a,
                        b,
                        FixedJointBuilder::new()
                            .local_frame1(relative)
                            .contacts_enabled(false),
                    ),
                )
            }));
        }
    }
}

impl PhysicsWorld {
    pub(super) fn initialize_state(&mut self) {
        self.pieces = self
            .field_spec
            .pieces
            .iter()
            .enumerate()
            .map(|(id, p)| DynamicPieceState {
                id,
                kind: p.kind.clone(),
                variant: p.variant,
                active: true,
                static_body: p.static_body,
                moved: false,
                pos_m: p.pos_m,
                quat_xyzw: p.quat_xyzw,
                vel_mps: [0.0; 3],
                angvel_radps: [0.0; 3],
                radius_m: p.radius_m,
                half_len_m: p.half_len_m,
                pin_halves: p.pin_halves,
                cup_top_opaque: p.cup_top_opaque,
                nested_in: p.nested_in,
                captured_by: None,
                init_pos_m: p.pos_m,
            })
            .collect();

        self.toggles = self
            .field_spec
            .toggles
            .iter()
            .map(|t| DynamicToggleState {
                id: t.id.clone(),
                quadrant: t.quadrant.clone(),
                state: t.initial_state,
                angle_rad: seat_angle(t.initial_state),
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
                    if !pair.has_any_active_contact() {
                        continue;
                    }
                    let other = if pair.collider1 == c_handle {
                        pair.collider2
                    } else {
                        pair.collider1
                    };
                    if let Some(col) = self.engine.sim.colliders.get(other) {
                        match col.user_data {
                            WALL => {
                                colliding = true;
                                touching_perimeter = true;
                            }
                            GOAL => {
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
            if self.engine.nests.get(i).is_none_or(|n| n.is_none()) {
                piece.nested_in = None;
            }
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
            tog_state.angle_rad = angle;
            tog_state.state = if angle <= -SEAT * 0.72 {
                ToggleState::Red
            } else if angle >= SEAT * 0.72 {
                ToggleState::Blue
            } else {
                ToggleState::Neutral
            };
            let mut touched = false;
            for &ch in rb.colliders() {
                for pair in self.engine.sim.narrow_phase.contact_pairs_with(ch) {
                    if !pair.has_any_active_contact() {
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
                        .is_some_and(|c| c.user_data == ROBOT)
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
        let n = self.robot.joints.len();
        if self.joints.len() != n {
            self.joints.resize_with(n, Default::default);
        }
        for i in 0..n {
            let j_spec = &self.robot.joints[i];
            let (pos, vel, is_prismatic) = match (
                self.robot_physics.links.get(&j_spec.parent_body),
                self.robot_physics.links.get(&j_spec.child_body),
            ) {
                (Some(&ph), Some(&ch)) => {
                    let pb = &self.engine.sim.bodies[ph];
                    let cb = &self.engine.sim.bodies[ch];
                    let rel = pb.position().inverse() * *cb.position();
                    let rel_w = pb.position().rotation.inverse() * (cb.angvel() - pb.angvel());
                    let JointKind::Revolute { axis, .. } = j_spec.kind;
                    let ax = Vector::from(axis).normalize_or(Vector::X);
                    let init_rel = self
                        .robot_physics
                        .joint_init_rel_rot
                        .get(i)
                        .copied()
                        .unwrap_or(Rotation::IDENTITY);
                    let rel_delta = rel.rotation * init_rel.inverse();
                    let prev = self
                        .robot_physics
                        .joint_positions
                        .get(i)
                        .copied()
                        .unwrap_or(0.0);
                    let ang = unwrap(hinge_angle(rel_delta, ax), prev);
                    let w = rel_w.dot(ax);
                    (ang, w, false)
                }
                _ => (0.0, 0.0, false),
            };
            if let Some(p) = self.robot_physics.joint_positions.get_mut(i) {
                *p = pos;
            }
            if let Some(v) = self.robot_physics.joint_velocities.get_mut(i) {
                *v = vel;
            }
            let joint = &mut self.joints[i];
            joint.position = pos;
            joint.velocity = vel;
            joint.is_prismatic = is_prismatic;
        }
        self.sync_mechanical_encoders();
    }
}

pub(super) fn seat_angle(state: ToggleState) -> f64 {
    match state {
        ToggleState::Neutral => 0.0,
        ToggleState::Red => -SEAT,
        ToggleState::Blue => SEAT,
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
