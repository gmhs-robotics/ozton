//! A rounded triangular extrusion resting on two inclined seats. The axle
//! both slides in the end-plate slots and spins (V5RC Override Q&A 3171).
use core::f64::consts::{FRAC_PI_6, PI, TAU};

use rapier3d_f64::prelude::*;

use crate::{ToggleSpec, ToggleState, engineering::toggle};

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
// Cross section from the Override manual, Appendix A, p. 136. The axle
// is 30.2 mm below the tip and 51.6 - 30.2 mm above the opposite flat.
// The rounded triangle is an equilateral core swept by a circular arc.
pub(super) const FACE_WIDTH_M: f64 = toggle::FACE_WIDTH_M;
const TIP: f64 = toggle::TIP;
const FLAT: f64 = toggle::SECTION_HEIGHT_M - TIP;
const CORE: f64 = 2. * (TIP - FLAT);
const ROUND: f64 = TIP - CORE;
// Measured in the local frame of override.glb toggle_mount. The ends of
// the axle slot differ by 12.1 mm vertically and 2.1 mm outboard.
const RISE: f64 = toggle::RISE;
const RUN: f64 = toggle::RUN;

impl ToggleSpec {
    // Preserve the proportions of the field extrusion if the face width changes.
    fn section_scale(&self) -> f64 {
        self.face_width_m / FACE_WIDTH_M
    }

    fn frame(&self) -> Rotation {
        let [x, y, _] = self.hinge_axis;
        Rotation::from_rotation_z(y.atan2(x))
    }

    pub(crate) fn seats(&self) -> [ColliderBuilder; 2] {
        // The bracket top faces span 279.4..310.4 mm along either end
        // and slope down 30 degrees towards the outside of the field.
        let seat = self.frame() * Rotation::from_rotation_x(-FRAC_PI_6);
        let half_thickness = toggle::SEAT_THICKNESS_M / 2.;
        let center = Vector::from(self.center_m);
        [-1., 1.].map(|side| {
            let local = Vector::new(
                side * (self.length_m * 0.5 - toggle::SEAT_END_OFFSET_M),
                toggle::SEAT_OUTBOARD_OFFSET_M,
                -FLAT * self.section_scale() - half_thickness,
            );
            ColliderBuilder::cuboid(
                toggle::SEAT_HALF_LENGTH_M,
                toggle::SEAT_HALF_WIDTH_M,
                half_thickness,
            )
            .position(Pose::from_parts(center + seat * local, seat))
        })
    }

    pub(crate) fn builders(&self) -> (RigidBodyBuilder, ColliderBuilder, GenericJointBuilder) {
        let frame = self.frame();
        let center = Vector::from(self.center_m);
        let axis = frame * Vector::X;
        let angle = self.initial_state.angle();
        let slot = frame * Rotation::from_rotation_x(-RUN.atan2(RISE));
        let joint =
            GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES & !JointAxesMask::LIN_Z)
                .local_frame1(Pose::from_parts(center, slot))
                .local_frame2(Pose::from_parts(Vector::ZERO, slot))
                .limits(JointAxis::LinZ, [0., RISE.hypot(RUN)])
                .contacts_enabled(false);
        let scale = self.section_scale();
        let core = CORE * scale;
        let vertices: Vec<_> = [-0.5, 0.5]
            .into_iter()
            .flat_map(|end| {
                (0..3).map(move |i| {
                    let (sin, cos) = (i as f64 * SEAT).sin_cos();
                    frame * Vector::new(end * self.length_m, -core * cos, core * sin)
                })
            })
            .collect();
        // Rapier computes mass from the inner triangle only. Model the
        // hollow extrusion with the 3 mm wall measured in toggle_bar.
        let (outer_area, outer_j) = section(ROUND);
        let (inner_area, inner_j) = section(ROUND - toggle::SHELL_THICKNESS_M);
        let mass = toggle::MASS_KG; // Existing nominal assembly mass, not a measured value.
        let axial = mass * scale.powi(2) * (outer_j - inner_j) / (outer_area - inner_area);
        let transverse = axial * 0.5 + mass * self.length_m.powi(2) / 12.;
        let inertia = MassProperties::with_principal_inertia_frame(
            Vector::ZERO,
            mass,
            Vector::new(axial, transverse, transverse),
            frame,
        );
        (
            // The axle slides and rotates against the seats during impacts.
            // Keep 62.5 µs solver substeps on this contact island at 1 kHz.
            RigidBodyBuilder::dynamic()
                .additional_solver_iterations(8)
                .pose(Pose::from_parts(
                    center,
                    Rotation::from_axis_angle(axis, angle),
                )),
            ColliderBuilder::round_convex_hull(&vertices, ROUND * scale)
                .expect("nondegenerate toggle bar")
                .mass_properties(inertia),
            joint,
        )
    }
}

// Area and polar second moment of the core triangle, three edge strips,
// and three 120 degree circular sectors centered on the core vertices.
fn section(r: f64) -> (f64, f64) {
    let edge = 3_f64.sqrt() * CORE;
    let triangle = 0.75 * edge * CORE;
    let strips = 3. * edge * r;
    let sectors = PI * r * r;
    let polar = triangle * CORE.powi(2) / 4.
        + strips * (edge.powi(2) / 12. + r.powi(2) / 12. + ((CORE + r) / 2.).powi(2))
        + sectors * (CORE.powi(2) + r.powi(2) / 2.)
        + 2. * edge * r.powi(3);
    (triangle + strips + sectors, polar)
}
