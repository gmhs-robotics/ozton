use super::{DrivetrainOrigin, RobotCadBundle};
use crate::{
    components::chassis::body_mass_kg,
    spec::{BodySpec, ColliderShape, ColliderSpec, ColliderSurface, PhysicsParams, identity_quat},
    vex_specs::{MassMode, VEX_BATTERY_MASS_KG, VEX_BRAIN_MASS_KG},
};

fn local_point(body: &super::CadBodySpec, point: [f64; 3]) -> [f64; 3] {
    use rapier3d_f64::prelude::{Rotation, Vector};
    if body.is_chassis {
        return point;
    }
    let q = Rotation::from_array(body.initial_quat_onshape_xyzw);
    (q.inverse() * (Vector::from(point) - Vector::from(body.initial_pos_onshape_m))).into()
}

fn collider_centroid_local(col: &ColliderSpec) -> [f64; 3] {
    match &col.shape {
        ColliderShape::ConvexPoints { points_m } if !points_m.is_empty() => {
            let inv = 1.0 / points_m.len() as f64;
            let mut sum = [0.0; 3];
            for p in points_m {
                sum[0] += p[0];
                sum[1] += p[1];
                sum[2] += p[2];
            }
            let local_avg = [sum[0] * inv, sum[1] * inv, sum[2] * inv];
            let q = rapier3d_f64::prelude::Rotation::from_xyzw(
                col.local_quat_xyzw[0],
                col.local_quat_xyzw[1],
                col.local_quat_xyzw[2],
                col.local_quat_xyzw[3],
            );
            let rotated = q * rapier3d_f64::prelude::Vector::from(local_avg);
            [
                col.local_pos_m[0] + rotated.x,
                col.local_pos_m[1] + rotated.y,
                col.local_pos_m[2] + rotated.z,
            ]
        }
        _ => col.local_pos_m,
    }
}

fn sq_dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

impl RobotCadBundle {
    pub fn onshape_mass_scale(&self) -> Option<f64> {
        let total = self.constraints.total_mass_kg;
        self.constraints
            .mass_breakdown
            .onshape_reported_kg
            .filter(|&m| m.is_finite() && total.is_finite() && m > 0. && total > 0.)
            .map(|m| m / total)
    }

    pub(super) fn compile_bodies(&self, origin: DrivetrainOrigin) -> Vec<BodySpec> {
        let mass_scale = match self.overrides.mass_mode {
            MassMode::VexAndOnshapeHybrid => 1.0,
            MassMode::OnshapeReported => self.onshape_mass_scale().unwrap_or(1.0),
        };
        let additional_mass_kg = if self.overrides.include_device_mass {
            let brain_m =
                if self.constraints.detected_brain.is_none() && self.overrides.include_brain {
                    VEX_BRAIN_MASS_KG
                } else {
                    0.0
                };
            let bat_m =
                if self.constraints.detected_battery.is_none() && self.overrides.include_battery {
                    VEX_BATTERY_MASS_KG
                } else {
                    0.0
                };
            brain_m + bat_m
        } else {
            0.0
        };

        let mut bodies = Vec::with_capacity(self.constraints.bodies.len());
        for cb in &self.constraints.bodies {
            let mut colliders = cb.colliders.clone();
            if let Some(wf) = self.overrides.wheel_friction.get(&cb.id) {
                for col in &mut colliders {
                    if let ColliderSurface::AnisotropicWheel { kind, .. } = &mut col.surface
                        && let Some(override_kind) = wf.kind
                    {
                        *kind = override_kind;
                    }
                }
            }
            // Early imports stored paths on wheels only. Recover the binding only
            // for a unique cylinder at the same CAD center and radius (within 1 µm).
            for wheel in self
                .constraints
                .wheels
                .iter()
                .filter(|w| w.body_id == cb.id && w.is_flex_wheel())
            {
                if colliders.iter().any(|c| c.occurrence == wheel.occurrence) {
                    continue;
                }
                let center = local_point(cb, wheel.center_onshape_m);
                let mut candidates = colliders.iter_mut().filter(|c| {
                    c.occurrence.is_empty()
                    && matches!(c.surface, ColliderSurface::AnisotropicWheel { .. })
                    && matches!(c.shape, ColliderShape::Cylinder { radius_m, .. } if (radius_m - wheel.radius_m).abs() <= 1e-6)
                    && sq_dist(c.local_pos_m, center) <= 1e-12
                });
                if let Some(c) = candidates.next()
                    && candidates.next().is_none()
                {
                    c.occurrence.clone_from(&wheel.occurrence);
                }
            }
            let mut poly_mass_delta_kg = 0.0;
            for poly in self
                .overrides
                .components
                .polycarbonates
                .values()
                .filter(|p| p.body_id == cb.id)
            {
                poly_mass_delta_kg += poly.mass_delta_kg();
                let mut matched = false;
                for col in &mut colliders {
                    if !poly.occurrence.is_empty() && col.occurrence == poly.occurrence {
                        col.material = Some(poly.material);
                        col.restitution = poly.restitution;
                        col.optically_clear = poly.finish.is_optically_clear();
                        matched = true;
                    }
                }
                // Legacy bundles imported before per-collider occurrence tags: bind the closest
                // untagged standard collider near the polycarbonate part's Onshape centroid.
                if !matched && let Some(hint_onshape) = poly.collider_hint_onshape_m {
                    let hint_local = local_point(cb, hint_onshape);
                    if let Some((_, col)) = colliders
                        .iter_mut()
                        .filter(|c| {
                            c.occurrence.is_empty()
                                && matches!(c.surface, ColliderSurface::Standard)
                        })
                        .map(|c| (sq_dist(collider_centroid_local(c), hint_local), c))
                        .filter(|(d2, _)| *d2 <= 0.06 * 0.06)
                        .min_by(|(a, _), (b, _)| a.total_cmp(b))
                    {
                        col.material = Some(poly.material);
                        col.restitution = poly.restitution;
                        col.optically_clear = poly.finish.is_optically_clear();
                    }
                }
            }
            for col in &mut colliders {
                if !col.occurrence.is_empty()
                    && let Some(assignment) = self
                        .overrides
                        .contact_materials
                        .iter()
                        .find(|assignment| assignment.occurrence == col.occurrence)
                {
                    col.material = Some(assignment.material);
                }
            }
            let (init_pos, init_quat) = if cb.is_chassis {
                // Chassis rigid body frame IS the drivetrain origin; shift chassis colliders & CoM
                // from Onshape origin `(0, 0, 0)` into drivetrain origin coordinates.
                for col in &mut colliders {
                    col.local_pos_m = origin.point_to_drivetrain(col.local_pos_m);
                    col.local_quat_xyzw = origin.quat_to_drivetrain(col.local_quat_xyzw);
                    if let ColliderSurface::AnisotropicWheel {
                        spin_axis_local, ..
                    } = &mut col.surface
                    {
                        *spin_axis_local = origin.vector_to_drivetrain(*spin_axis_local);
                    }
                }
                ([0.0; 3], identity_quat())
            } else {
                (
                    origin.point_to_drivetrain(cb.initial_pos_onshape_m),
                    origin.quat_to_drivetrain(cb.initial_quat_onshape_xyzw),
                )
            };
            let com_local_m = if cb.is_chassis {
                origin.point_to_drivetrain(cb.com_local_m)
            } else {
                cb.com_local_m
            };
            let base_mass = body_mass_kg(cb.mass_kg);
            let devices = if cb.is_chassis {
                additional_mass_kg
            } else {
                0.
            };
            let final_mass = body_mass_kg(base_mass * mass_scale + devices + poly_mass_delta_kg);
            let inertia_factor = final_mass / base_mass;
            let inertia_diag_kg_m2 = cb
                .inertia_diag_kg_m2
                .map(|i| (i * inertia_factor).max(1e-5));
            bodies.push(BodySpec {
                id: cb.id.clone(),
                name: cb.name.clone(),
                is_chassis: cb.is_chassis,
                mass_kg: final_mass,
                com_local_m,
                inertia_diag_kg_m2,
                initial_pos_local_m: init_pos,
                initial_quat_xyzw: init_quat,
                colliders,
                mesh_node: None,
            });
        }

        bodies
    }

    pub(super) fn compile_physics(
        &self,
        origin: DrivetrainOrigin,
        bodies: &[BodySpec],
    ) -> PhysicsParams {
        if let Some(physics) = self
            .overrides
            .physics
            .filter(|_| !self.overrides.derive_mass)
        {
            return physics;
        }
        let compiled_total_mass_kg: f64 = bodies.iter().map(|b| b.mass_kg).sum();
        let inertia_scale = compiled_total_mass_kg / self.constraints.total_mass_kg.max(1e-6);
        PhysicsParams {
            mass_kg: compiled_total_mass_kg,
            com_offset_m: origin.point_to_drivetrain(self.constraints.com_onshape_m),
            inertia_diag_kg_m2: self
                .constraints
                .inertia_diag_kg_m2
                .map(|i| (i * inertia_scale).max(1e-4)),
            ..self.overrides.physics.unwrap_or_default()
        }
    }
}
