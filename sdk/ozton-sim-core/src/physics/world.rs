//! Rapier 3D world construction, joint setup, and state synchronization (Z-up field frame).

use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{
    contacts::AnisotropicCollider,
    mechanics::MechanicalNetwork,
    ChassisTruth, DynamicPieceState, DynamicToggleState, FieldSpec, JointStateSnapshot,
    PhysicsWorld, SimRobotSpec,
};
use crate::{ColliderShape, ColliderSurface, GamePieceKind, GamePieceSpec, JointKind, ToggleState};

pub(super) const G: f64 = 9.80665;
pub(super) const SEAT: f64 = 25_f64.to_radians();
pub(super) const ROBOT: u128 = 1;
pub(super) const FLOOR: u128 = 2;
pub(super) const WALL: u128 = 3;
pub(super) const GOAL: u128 = 4;
pub(super) const TOGGLE_BASE: u128 = 50;
pub(super) const PIECE: u128 = 100;

#[derive(Default)]
pub(super) struct Engine {
    pub sim: rapier3d_f64::prelude::PhysicsWorld,
    pub chassis: RigidBodyHandle,
    pub links: BTreeMap<String, RigidBodyHandle>,
    pub joints: Vec<Option<ImpulseJointHandle>>,
    pub joint_init_rel_rot: Vec<Rotation>,
    pub joint_positions: Vec<f64>,
    pub joint_velocities: Vec<f64>,
    pub pieces: Vec<RigidBodyHandle>,
    pub nests: Vec<Option<ImpulseJointHandle>>,
    pub toggles: Vec<RigidBodyHandle>,
    pub mechanics: MechanicalNetwork,
    pub wheel_colliders: Vec<AnisotropicCollider>,
    pub sensors: super::sensors::Sampling,
    pub prev_linvel: Vector,
    pub prev_angvel: Vector,
    pub accel_body: [f64; 3],
    pub alpha_body: [f64; 3],
    pub slip_left_mps: f64,
    pub slip_right_mps: f64,
}

pub(super) fn pose(p: [f64; 3], q: [f64; 4]) -> Pose {
    let rot = Rotation::from_array(q);
    let rot = if rot.length_squared() > 1e-12 {
        rot.normalize()
    } else {
        Rotation::IDENTITY
    };
    Pose::from_parts(p.into(), rot)
}

fn collider(shape: &ColliderShape, mut at: Pose) -> ColliderBuilder {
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
        ColliderShape::CapsuleY {
            half_height_m,
            radius_m,
        } => ColliderBuilder::capsule_y(half_height_m.max(1e-4), radius_m.max(1e-4)),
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
                Pose::from_parts(Vector::ZERO, Rotation::from_rotation_z(i as f64 * FRAC_PI_4)),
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

fn piece_collider(p: &GamePieceSpec) -> ColliderBuilder {
    let z_up = Rotation::from_rotation_x(FRAC_PI_2);
    let cylinder = |h, r| (Pose::from_parts(Vector::ZERO, z_up), SharedShape::cylinder(h, r));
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
    .friction(0.48)
    .restitution(0.14)
}

impl Engine {
    pub fn new(robot: &SimRobotSpec, field: &FieldSpec, start: (f64, f64, f64)) -> Self {
        let mut e = Self::default();
        e.sim.gravity = -Vector::Z * G;
        e.sim.integration_parameters.num_solver_iterations = 8;
        e.build_field(field);

        let origin = Pose::from_parts(
            Vector::new(start.0, start.1, 0.0),
            Rotation::from_rotation_z(start.2),
        );
        // Group 1 = robot links; they collide with everything EXCEPT other Group 1 links.
        let groups = InteractionGroups::new(Group::GROUP_1, !Group::GROUP_1, InteractionTestMode::And);
        let mut pending_wheels: Vec<(
            ColliderHandle,
            RigidBodyHandle,
            String,
            crate::WheelSurfaceKind,
            [f64; 3],
            f64,
            Option<f64>,
            Option<f64>,
        )> = Vec::new();

        for link in &robot.bodies {
            let handle = e.sim.insert_body(
                RigidBodyBuilder::dynamic()
                    .pose(origin * pose(link.initial_pos_local_m, link.initial_quat_xyzw))
                    .additional_mass_properties(MassProperties::new(
                        link.com_local_m.into(),
                        link.mass_kg.max(0.01),
                        link.inertia_diag_kg_m2.into(),
                    ))
                    .can_sleep(false),
            );
            if link.is_chassis {
                e.chassis = handle;
            }
            e.links.insert(link.id.clone(), handle);
            for c in &link.colliders {
                let is_aniso = matches!(c.surface, ColliderSurface::AnisotropicWheel { .. });
                let mut cb = collider(&c.shape, pose(c.local_pos_m, c.local_quat_xyzw))
                    .friction(if is_aniso { 0.0 } else { c.friction })
                    .restitution(c.restitution)
                    .density(0.0)
                    .sensor(c.is_sensor)
                    .collision_groups(groups)
                    .user_data(ROBOT);
                if is_aniso {
                    cb = cb.friction_combine_rule(CoefficientCombineRule::Min);
                }
                let col_h = e.sim.insert_collider(cb, Some(handle));
                if let ColliderSurface::AnisotropicWheel {
                    kind,
                    spin_axis_local,
                    radius_m,
                    mu_long,
                    mu_lat,
                } = c.surface
                {
                    pending_wheels.push((
                        col_h,
                        handle,
                        link.id.clone(),
                        kind,
                        spin_axis_local,
                        radius_m,
                        mu_long,
                        mu_lat,
                    ));
                }
            }
        }
        if !e.sim.bodies.contains(e.chassis) {
            e.chassis = e
                .sim
                .insert_body(RigidBodyBuilder::dynamic().pose(origin).can_sleep(false));
            e.links.insert("chassis".into(), e.chassis);
        }
        e.update_mass(robot);
        e.build_joints(robot);
        e.mechanics = MechanicalNetwork::compile(robot);
        // Physically reflect coupled motor rotor + shaft inertia onto each revolute child body
        // so tiny CAD gears/wheels coupled to a V5 motor accelerate with true rotor+load inertia
        // while still transmitting 100% of static/stall motor torque.
        for (ji, &j_ref_i) in e.mechanics.joint_reflected_inertia.iter().enumerate() {
            if j_ref_i <= 1e-7 {
                continue;
            }
            let Some(j_spec) = robot.joints.get(ji) else {
                continue;
            };
            if !matches!(j_spec.kind, JointKind::Revolute { .. }) {
                continue;
            }
            if let Some(&ch) = e.links.get(&j_spec.child_body)
                && let Some(body_spec) = robot.bodies.iter().find(|b| b.id == j_spec.child_body)
                && !body_spec.is_chassis
            {
                let add_i = j_ref_i.clamp(0.0, 0.02);
                let mut diag = body_spec.inertia_diag_kg_m2;
                diag[0] += add_i;
                diag[1] += add_i;
                diag[2] += add_i;
                e.sim.bodies[ch].set_additional_mass_properties(
                    MassProperties::new(
                        body_spec.com_local_m.into(),
                        body_spec.mass_kg.max(0.01),
                        diag.into(),
                    ),
                    true,
                );
            }
        }

        for (col_h, body_h, link_id, kind, spin_axis_local, _radius_m, mu_long, mu_lat) in
            pending_wheels
        {
            let joint_match = robot
                .joints
                .iter()
                .enumerate()
                .find(|(_, j)| j.child_body == link_id);
            let parent_body = joint_match
                .and_then(|(_, j)| e.links.get(&j.parent_body).copied());
            let joint_index = joint_match.map(|(i, _)| i);
            e.wheel_colliders.push(AnisotropicCollider {
                collider: col_h,
                body: body_h,
                parent_body,
                joint_index,
                kind,
                spin_axis_local: Vector::from(spin_axis_local).normalize_or(Vector::X),
                mu_long,
                mu_lat,
                last_slip_mps: 0.0,
            });
        }
        e
    }

    pub fn update_mass(&mut self, robot: &SimRobotSpec) {
        let p = robot.physics;
        let chassis_spec = robot.bodies.iter().find(|b| b.is_chassis);
        let mut total_body_mass = 0.0;
        let mut weighted_com = Vector::ZERO;
        let mut other_mass = 0.0;
        for b in &robot.bodies {
            let m = b.mass_kg.max(0.01);
            let b_pose = pose(b.initial_pos_local_m, b.initial_quat_xyzw);
            let com_robot = b_pose.transform_point(b.com_local_m.into());
            total_body_mass += m;
            weighted_com += com_robot * m;
            if !b.is_chassis {
                other_mass += m;
            }
        }
        let bodies_com = if total_body_mass > 1e-6 {
            weighted_com / total_body_mass
        } else {
            Vector::ZERO
        };
        let target_chassis_mass = if let Some(cs) = chassis_spec {
            if (p.mass_kg - total_body_mass).abs() < 0.02 {
                cs.mass_kg.max(0.05)
            } else {
                (p.mass_kg - other_mass).max(0.05)
            }
        } else {
            (p.mass_kg - other_mass).max(0.05)
        };
        let com_delta = Vector::from(p.com_offset_m) - bodies_com;
        let chassis_com = chassis_spec
            .map(|cs| Vector::from(cs.com_local_m))
            .unwrap_or(Vector::ZERO)
            + com_delta * (total_body_mass.max(target_chassis_mass) / target_chassis_mass);
        let chassis_inertia = if let Some(cs) = chassis_spec
            && robot.bodies.len() > 1
        {
            let scale = (target_chassis_mass / cs.mass_kg.max(0.05)).clamp(0.25, 4.0);
            Vector::from(cs.inertia_diag_kg_m2) * scale
        } else {
            p.inertia_diag_kg_m2.into()
        };

        let b = &mut self.sim.bodies[self.chassis];
        b.set_additional_mass_properties(
            MassProperties::new(chassis_com, target_chassis_mass, chassis_inertia),
            true,
        );
        b.recompute_mass_properties_from_colliders(&self.sim.colliders);
        for &handle in self.links.values() {
            for &c in self.sim.bodies[handle].colliders() {
                self.sim.colliders[c].set_restitution(p.restitution);
            }
        }
    }

    fn build_joints(&mut self, robot: &SimRobotSpec) {
        self.joints.clear();
        self.joint_init_rel_rot.clear();
        self.joint_positions.clear();
        self.joint_velocities.clear();
        for j in &robot.joints {
            let Some(&parent) = self.links.get(&j.parent_body) else {
                self.joints.push(None);
                self.joint_init_rel_rot.push(Rotation::IDENTITY);
                self.joint_positions.push(j.home_position);
                self.joint_velocities.push(0.0);
                continue;
            };
            let Some(&child) = self.links.get(&j.child_body) else {
                self.joints.push(None);
                self.joint_init_rel_rot.push(Rotation::IDENTITY);
                self.joint_positions.push(j.home_position);
                self.joint_velocities.push(0.0);
                continue;
            };
            let a1 = Vector::from(j.parent_anchor_m);
            let a2 = Vector::from(j.child_anchor_m);
            let q_p = self.sim.bodies[parent].position().rotation;
            let q_c = self.sim.bodies[child].position().rotation;
            self.joint_init_rel_rot.push((q_p.inverse() * q_c).normalize());
            let aligned_frames = |axis: [f64; 3], fallback: Vector| -> (Pose, Pose) {
                let ax1 = Vector::from(axis).normalize_or(fallback);
                let basis1 = Rotation::from_rotation_arc(Vector::X, ax1);
                let basis2 = (q_c.inverse() * q_p * basis1).normalize();
                (Pose::from_parts(a1, basis1), Pose::from_parts(a2, basis2))
            };
            let handle = match j.kind {
                JointKind::Fixed => {
                    let relative = self.sim.bodies[parent].position().inverse()
                        * *self.sim.bodies[child].position();
                    let data = FixedJointBuilder::new()
                        .local_frame1(relative)
                        .contacts_enabled(false);
                    Some(self.sim.insert_impulse_joint(parent, child, data))
                }
                JointKind::Revolute { axis, limits_rad } => {
                    let (f1, f2) = aligned_frames(axis, Vector::X);
                    let mut b = GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                        .local_frame1(f1)
                        .local_frame2(f2)
                        .contacts_enabled(false);
                    if let Some([lo, hi]) = limits_rad {
                        b = b.limits(JointAxis::AngX, [lo, hi]);
                    }
                    Some(self.sim.insert_impulse_joint(parent, child, b))
                }
                JointKind::Prismatic { axis, limits_m } => {
                    let (f1, f2) = aligned_frames(axis, Vector::Z);
                    let mut b = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
                        .local_frame1(f1)
                        .local_frame2(f2)
                        .contacts_enabled(false);
                    if let Some([lo, hi]) = limits_m {
                        b = b.limits(JointAxis::LinX, [lo, hi]);
                    }
                    Some(self.sim.insert_impulse_joint(parent, child, b))
                }
                JointKind::Cylindrical {
                    axis,
                    linear_limits_m,
                    angular_limits_rad,
                } => {
                    let (f1, f2) = aligned_frames(axis, Vector::Z);
                    let mut b = GenericJointBuilder::new(
                        JointAxesMask::LIN_Y
                            | JointAxesMask::LIN_Z
                            | JointAxesMask::ANG_Y
                            | JointAxesMask::ANG_Z,
                    )
                    .local_frame1(f1)
                    .local_frame2(f2)
                    .contacts_enabled(false);
                    if let Some([lo, hi]) = linear_limits_m {
                        b = b.limits(JointAxis::LinX, [lo, hi]);
                    }
                    if let Some([lo, hi]) = angular_limits_rad {
                        b = b.limits(JointAxis::AngX, [lo, hi]);
                    }
                    Some(self.sim.insert_impulse_joint(parent, child, b))
                }
                JointKind::Spherical => {
                    let b = SphericalJointBuilder::new()
                        .local_anchor1(a1)
                        .local_anchor2(a2)
                        .contacts_enabled(false);
                    Some(self.sim.insert_impulse_joint(parent, child, b))
                }
            };
            self.joints.push(handle);
            self.joint_positions.push(j.home_position);
            self.joint_velocities.push(0.0);
        }
    }

    fn build_field(&mut self, f: &FieldSpec) {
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
            for (dx, dy, px, py) in [
                (x + 2.0 * t, t, 0.0, s * (y + t)),
                (t, y, s * (x + t), 0.0),
            ] {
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
                    .pose(Pose::from_parts(center, Rotation::from_axis_angle(axis, angle)))
                    .angular_damping(1.2),
                ColliderBuilder::cuboid(t.length_m * 0.5, t.face_width_m * 0.5, t.face_width_m * 0.36)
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
                piece_collider(p).user_data(PIECE + i as u128),
            );
            self.pieces.push(handle);
        }
        for (i, p) in f.pieces.iter().enumerate() {
            self.nests.push(p.nested_in.and_then(|parent| {
                let &a = self.pieces.get(parent)?;
                let b = self.pieces[i];
                let relative = self.sim.bodies[a].position().inverse() * *self.sim.bodies[b].position();
                Some(self.sim.insert_impulse_joint(
                    a,
                    b,
                    FixedJointBuilder::new()
                        .local_frame1(relative)
                        .contacts_enabled(false),
                ))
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
                is_prismatic: matches!(j.kind, JointKind::Prismatic { .. } | JointKind::Cylindrical { .. }),
            })
            .collect();

        self.engine.sensors = super::sensors::Sampling::new(&self.robot);
        self.read_world(0.001);
        self.read_joints();
    }

    pub(super) fn prepare_step(&mut self) {
        let body = &self.engine.sim.bodies[self.engine.chassis];
        self.engine.prev_linvel = body.velocity_at_point(body.position().translation);
        self.engine.prev_angvel = body.angvel();
    }

    pub(super) fn read_world(&mut self, dt: f64) {
        let body = &self.engine.sim.bodies[self.engine.chassis];
        let p = body.position();
        // Rapier stores center-of-mass velocity. Sensors and truth use the tracking origin.
        let linvel = body.velocity_at_point(p.translation);
        let angvel = body.angvel();

        let (yaw, pitch, roll) = quat_to_ypr(p.rotation);
        let heading = unwrap(yaw, self.chassis.heading_rad);
        let (s, c) = heading.sin_cos();
        let v_right = linvel.x * c + linvel.y * s;
        let v_fwd = -linvel.x * s + linvel.y * c;

        let inv_dt = if dt > 1e-9 { 1.0 / dt } else { 0.0 };
        let ax_w = (linvel.x - self.engine.prev_linvel.x) * inv_dt;
        let ay_w = (linvel.y - self.engine.prev_linvel.y) * inv_dt;
        let az_w = (linvel.z - self.engine.prev_linvel.z) * inv_dt;
        let a_local = p.rotation.inverse() * Vector::new(ax_w, ay_w, az_w);
        self.engine.accel_body = [
            a_local.x.clamp(-60.0, 60.0),
            a_local.y.clamp(-60.0, 60.0),
            a_local.z.clamp(-60.0, 60.0),
        ];
        let alpha_w = (angvel - self.engine.prev_angvel) * inv_dt;
        let alpha_local = p.rotation.inverse() * alpha_w;
        self.engine.alpha_body = [
            alpha_local.x.clamp(-80.0, 80.0),
            alpha_local.y.clamp(-80.0, 80.0),
            alpha_local.z.clamp(-80.0, 80.0),
        ];

        // Detect hard structural contacts (walls/goals) and perimeter contact across all robot bodies.
        let mut colliding = false;
        let mut touching_perimeter = false;
        for &rb_h in self.engine.links.values() {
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
            slip_left_mps: self.engine.slip_left_mps,
            slip_right_mps: self.engine.slip_right_mps,
            colliding,
            touching_perimeter,
        };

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
            let disp = (piece.pos_m[0] - piece.init_pos_m[0]).hypot(piece.pos_m[1] - piece.init_pos_m[1]);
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
                self.engine.links.get(&j_spec.parent_body),
                self.engine.links.get(&j_spec.child_body),
            ) {
                (Some(&ph), Some(&ch)) => {
                    let pb = &self.engine.sim.bodies[ph];
                    let cb = &self.engine.sim.bodies[ch];
                    let rel = pb.position().inverse() * *cb.position();
                    let rel_w = pb.position().rotation.inverse() * (cb.angvel() - pb.angvel());
                    match j_spec.kind {
                        JointKind::Prismatic { axis, .. } | JointKind::Cylindrical { axis, .. } => {
                            let ax = Vector::from(axis).normalize_or(Vector::Z);
                            let anchor_p = Vector::from(j_spec.parent_anchor_m);
                            let anchor_c_in_p =
                                rel.translation + rel.rotation * Vector::from(j_spec.child_anchor_m);
                            let disp = (anchor_c_in_p - anchor_p).dot(ax);
                            let anchor = pb.position().transform_point(anchor_c_in_p);
                            let v = (cb.velocity_at_point(anchor) - pb.velocity_at_point(anchor))
                                .dot(pb.position().rotation * ax);
                            (disp, v, true)
                        }
                        JointKind::Revolute { axis, .. } => {
                            let ax = Vector::from(axis).normalize_or(Vector::X);
                            let init_rel = self
                                .engine
                                .joint_init_rel_rot
                                .get(i)
                                .copied()
                                .unwrap_or(Rotation::IDENTITY);
                            let rel_delta = rel.rotation * init_rel.inverse();
                            let prev = self.engine.joint_positions.get(i).copied().unwrap_or(0.0);
                            let ang = unwrap(hinge_angle(rel_delta, ax), prev);
                            let w = rel_w.dot(ax);
                            (ang, w, false)
                        }
                        JointKind::Fixed | JointKind::Spherical => (0.0, 0.0, false),
                    }
                }
                _ => (0.0, 0.0, false),
            };
            if let Some(p) = self.engine.joint_positions.get_mut(i) {
                *p = pos;
            }
            if let Some(v) = self.engine.joint_velocities.get_mut(i) {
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
pub(super) fn quat_to_ypr(q: Rotation) -> (f64, f64, f64) {
    let q = q.normalize();
    let (x, y, z, w) = (q.x, q.y, q.z, q.w);
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    (yaw, pitch, roll)
}
