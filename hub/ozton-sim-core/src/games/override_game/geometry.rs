//! Collision geometry and hinge detents used by the physical field.
use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use rapier3d_f64::prelude::*;

use crate::{GamePieceKind, GamePieceSpec, GoalSpec, ToggleSpec, ToggleState};

const SEAT: f64 = TAU / 3.;
impl ToggleState {
    pub fn angle(self) -> f64 {
        match self {
            Self::Neutral => 0.,
            Self::Red => -SEAT,
            Self::Blue => SEAT,
        }
    }
    pub(crate) fn nearest(angle: f64) -> Self {
        let angle = angle.sin().atan2(angle.cos());
        if angle < -SEAT * 0.5 {
            Self::Red
        } else if angle > SEAT * 0.5 {
            Self::Blue
        } else {
            Self::Neutral
        }
    }
}
impl ToggleSpec {
    pub(crate) fn builders(&self) -> (RigidBodyBuilder, ColliderBuilder, RevoluteJointBuilder) {
        let axis = Vector::from(self.hinge_axis).normalize_or(Vector::X);
        let center = Vector::from(self.center_m);
        let angle = self.initial_state.angle();
        // Rounded triangular extrusion. The local +Y direction points
        // away from the playing surface on all four walls.
        let outward = Vector::Z.cross(axis);
        let r = self.face_width_m * 0.5 / 3_f64.sqrt();
        // Rapier uses only the inner triangle for round-hull inertia.
        // Integrate the uniform extrusion's section as the triangle,
        // three edge rectangles and three 120-degree sectors (unit r).
        let mass = 0.36;
        let edge = 3_f64.sqrt();
        let area = 0.75 * edge + 3. * edge + PI;
        let polar = 3. * edge / 16. + 4. * edge + (1.5 * PI + 2. * edge);
        let axial = mass * r * r * polar / area;
        let transverse = axial * 0.5 + mass * self.length_m.powi(2) / 12.;
        let inertia = MassProperties::with_principal_inertia_frame(
            Vector::ZERO,
            mass,
            Vector::new(axial, transverse, transverse),
            Rotation::from_rotation_arc(Vector::X, axis),
        );
        let vertices: Vec<_> = [-0.5, 0.5]
            .into_iter()
            .flat_map(|end| {
                (0..3).map(move |i| {
                    let (sin, cos) = (i as f64 * SEAT).sin_cos();
                    axis * self.length_m * end + r * (Vector::Z * sin - outward * cos)
                })
            })
            .collect();
        (
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(
                    center,
                    Rotation::from_axis_angle(axis, angle),
                ))
                .angular_damping(1.2),
            ColliderBuilder::round_convex_hull(&vertices, r)
                .expect("nondegenerate toggle bar")
                .mass_properties(inertia),
            RevoluteJointBuilder::new(axis)
                .local_anchor1(center)
                .contacts_enabled(false),
        )
    }
    pub(crate) fn torque(&self, angle: f64, speed: f64) -> f64 {
        // Passive, periodic detent with a stable minimum at each face.
        // Provisional mechanical parameters, not a motor or a target state.
        const STIFFNESS_NM_PER_RAD: f64 = 1.6;
        const DAMPING_NM_S: f64 = 0.012;
        -STIFFNESS_NM_PER_RAD * (3. * angle).sin() / 3. - DAMPING_NM_S * speed
    }
}
impl GoalSpec {
    pub(crate) fn colliders(&self) -> [ColliderBuilder; 2] {
        let [x, y] = self.center_m;
        let base = self.riser_m + 0.002;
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

impl GamePieceSpec {
    pub(crate) fn default_collider(&self) -> ColliderBuilder {
        let p = self;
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
    }
}
