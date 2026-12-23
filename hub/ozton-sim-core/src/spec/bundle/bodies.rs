use super::{DrivetrainOrigin, RobotCadBundle};
use crate::{
    spec::{BodySpec, ColliderSurface, PhysicsParams, identity_quat},
    vex_specs::{MassMode, VEX_BATTERY_MASS_KG, VEX_BRAIN_MASS_KG},
};

impl RobotCadBundle {
    pub(super) fn compile_bodies(&self, origin: DrivetrainOrigin) -> Vec<BodySpec> {
        let mass_scale = match self.overrides.mass_mode {
            MassMode::VexAndOnshapeHybrid => 1.0,
            MassMode::OnshapeReported => self
                .constraints
                .mass_breakdown
                .onshape_reported_kg
                .filter(|&m| m > 0.05 && self.constraints.total_mass_kg > 0.05)
                .map_or(1.0, |reported| reported / self.constraints.total_mass_kg),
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
                    if let ColliderSurface::AnisotropicWheel {
                        kind,
                        mu_long,
                        mu_lat,
                        ..
                    } = &mut col.surface
                    {
                        if let Some(k) = wf.kind {
                            *kind = k;
                        }
                        if let Some(ml) = wf.mu_long {
                            *mu_long = Some(ml);
                        }
                        if let Some(mlat) = wf.mu_lat {
                            *mu_lat = Some(mlat);
                        }
                    }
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
            let base_mass = (cb.mass_kg * mass_scale).max(0.01);
            let final_mass = if cb.is_chassis {
                base_mass + additional_mass_kg
            } else {
                base_mass
            };
            let inertia_factor = final_mass / cb.mass_kg.max(1e-6);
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
        if let Some(physics) = self.overrides.physics {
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
            ..PhysicsParams::default()
        }
    }
}
