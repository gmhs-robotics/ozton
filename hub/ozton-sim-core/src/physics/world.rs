//! Rapier 3D field construction in a Z-up field frame.

use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use rapier3d_f64::prelude::*;

use super::{
    FieldSpec,
    contact_materials::{MaterialHooks, collider_material},
};
use crate::{ColliderShape, ContactMaterial, GamePieceKind, GamePieceSpec, ToggleState};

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
        self.sim.step_with_events(&MaterialHooks, &());
    }

    fn build_field(&mut self, f: &FieldSpec, material: &crate::field::setup::PieceMaterial) {
        let [x, y] = f.half_extents_m;
        let (t, h) = (f.wall_thickness_m * 0.5, f.wall_height_m * 0.5);
        self.sim.insert_collider(
            collider_material(
                ColliderBuilder::cuboid(x + 2.0 * t, y + 2.0 * t, 0.05)
                    .translation(-Vector::Z * 0.05)
                    .restitution(f.floor_restitution),
                FLOOR,
                f.floor_material,
                false,
            ),
            None,
        );
        for s in [-1.0, 1.0] {
            for (dx, dy, px, py) in [(x + 2.0 * t, t, 0.0, s * (y + t)), (t, y, s * (x + t), 0.0)] {
                self.sim.insert_collider(
                    collider_material(
                        ColliderBuilder::cuboid(dx, dy, h).translation(Vector::new(px, py, h)),
                        WALL,
                        f.wall_material,
                        false,
                    ),
                    None,
                );
            }
        }
        for o in &f.static_obstacles {
            self.sim.insert_collider(
                collider_material(
                    collider(&o.shape, pose(o.pos_m, o.quat_xyzw)).restitution(o.restitution),
                    GOAL,
                    o.material,
                    false,
                ),
                None,
            );
        }
        for g in &f.goals {
            let [gx, gy] = g.center_m;
            let base = g.riser_m + 0.002;
            self.sim.insert_collider(
                collider_material(
                    ring(0.0, g.housing_half_m, base * 0.5).translation(Vector::new(
                        gx,
                        gy,
                        base * 0.5,
                    )),
                    GOAL,
                    ContactMaterial::FieldPlastic,
                    false,
                ),
                None,
            );
            self.sim.insert_collider(
                collider_material(
                    ring(g.opening_radius_m, g.upper_half_m, (g.top_m - base) * 0.5)
                        .translation(Vector::new(gx, gy, (g.top_m + base) * 0.5)),
                    GOAL,
                    ContactMaterial::FieldPlastic,
                    false,
                ),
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
                collider_material(
                    ColliderBuilder::cuboid(
                        t.length_m * 0.5,
                        t.face_width_m * 0.5,
                        t.face_width_m * 0.36,
                    )
                    .position(Pose::from_parts(Vector::ZERO, q))
                    .mass(0.36),
                    TOGGLE_BASE + i as u128,
                    ContactMaterial::FieldPlastic,
                    false,
                ),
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
                collider_material(
                    piece_collider(p, material),
                    PIECE + i as u128,
                    material.material,
                    false,
                ),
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
