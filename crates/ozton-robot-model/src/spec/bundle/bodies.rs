use super::{DrivetrainOrigin, RobotCadBundle};
use crate::{
    components::chassis::body_mass_kg,
    spec::{BodySpec, ColliderSurface, PhysicsParams, identity_quat},
    vex_specs::{MassMode, VEX_BATTERY_MASS_KG, VEX_BRAIN_MASS_KG},
};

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
            let mut poly_mass_delta_kg = 0.0;
            for poly in self
                .overrides
                .components
                .polycarbonates
                .values()
                .filter(|p| p.body_id == cb.id)
            {
                poly_mass_delta_kg += poly.mass_delta_kg();
                for col in &mut colliders {
                    if !poly.occurrence.is_empty() && col.occurrence == poly.occurrence {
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
        let fidelity = self.overrides.fidelity;
        if let Some(mass) = self.overrides.mass_override {
            return PhysicsParams {
                mass_kg: mass.mass_kg,
                com_offset_m: mass.com_offset_m,
                inertia_diag_kg_m2: mass.inertia_diag_kg_m2,
                fidelity,
            };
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
            fidelity,
        }
    }
}
