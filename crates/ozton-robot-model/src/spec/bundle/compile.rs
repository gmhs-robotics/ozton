use std::collections::BTreeSet;

use super::{RobotCadBundle, SpecError};
use crate::spec::{SIM_SPEC_SCHEMA_VERSION, SimRobotSpec, SpecSource, fasteners, shielding};

/// Reuse mesh-local fits and validated hulls across edits to one CAD document.
/// Poses, assignments, materials, connectivity and contacts are recomputed.
#[derive(Default)]
pub struct CadCompiler {
    mesh: Option<(std::path::PathBuf, String, gltf::Gltf)>,
    profiles: fasteners::Profiles,
    routes: std::collections::HashMap<usize, Option<crate::components::mechanical::chain::Route>>,
    hulls: ozton_rigid_body::HullCache,
    skipped: BTreeSet<Vec<String>>,
}

impl CadCompiler {
    pub fn skipped_fasteners(&self) -> &BTreeSet<Vec<String>> {
        &self.skipped
    }

    pub fn compile(&mut self, bundle: &RobotCadBundle) -> Result<SimRobotSpec, SpecError> {
        self.skipped.clear();
        bundle.validate_hardware()?;
        let path = bundle.meshes_path();
        let digest = &bundle.manifest.meshes_sha256;
        if self
            .mesh
            .as_ref()
            .is_none_or(|(p, d, _)| p != &path || d != digest)
        {
            *self = Self::default();
            self.mesh = gltf::Gltf::open(&path)
                .ok()
                .map(|doc| (path, digest.clone(), doc));
        }
        bundle.compile_with(self)
    }
}

impl RobotCadBundle {
    /// Compile geometry and wiring into the simulation's physical robot.
    pub fn compile(&self) -> Result<SimRobotSpec, SpecError> {
        CadCompiler::default().compile(self)
    }

    fn compile_with(&self, compiler: &mut CadCompiler) -> Result<SimRobotSpec, SpecError> {
        let origin = self.effective_drivetrain_origin();

        let bodies = self.compile_bodies(origin);
        let chassis_id = bodies
            .iter()
            .find(|b| b.is_chassis)
            .map(|b| b.id.as_str())
            .unwrap_or("chassis");

        let (motors, sensors) = self.compile_devices(origin, chassis_id);
        let mut spec = SimRobotSpec {
            components: self.overrides.components.clone(),
            schema_version: SIM_SPEC_SCHEMA_VERSION,
            name: self.manifest.name.clone(),
            source: SpecSource::Onshape {
                url: self.manifest.onshape.url.clone(),
                document_id: self.manifest.onshape.document_id.clone(),
                wvm_type: self.manifest.onshape.wvm_type.clone(),
                wvm_id: self.manifest.onshape.wvm_id.clone(),
                microversion: self.manifest.onshape.microversion.clone(),
                element_id: self.manifest.onshape.element_id.clone(),
            },
            drivetrain_origin: origin,
            footprint: self.cad_footprint(),
            physics: self.compile_physics(origin, &bodies),
            brain: self.compile_brain(origin, chassis_id),
            battery: self.compile_battery(),
            joints: self.compile_joints(origin, chassis_id),
            connections: self.compile_connections(),
            cad: Some(self.compile_geometry(origin, chassis_id)),
            bodies,
            motors,
            sensors,
            start_poses: self.overrides.start_poses.clone(),
        };

        for wheel in &self.constraints.wheels {
            let id = crate::components::wheel::FlexWheel::key(&wheel.occurrence);
            if let Some(profile) = spec.components.flex_wheels.get_mut(&id) {
                profile.rubber_volume_m3 = wheel.rubber_volume_m3;
            } else if let Some(profile) = wheel.flex_wheel() {
                spec.components.flex_wheels.insert(id, profile);
            }
        }
        crate::components::gear::Gear::install(&mut spec, &self.constraints.gears)?;
        // Keep the original bodies, mass and mechanical bindings. Skip disabled
        // shapes before mesh refinement and Rapier construction.
        let disabled = &self.overrides.disabled_collisions;
        if !disabled.is_empty() {
            for body in &mut spec.bodies {
                body.colliders
                    .retain(|c| c.occurrence.is_empty() || !disabled.contains(&c.occurrence));
            }
        }
        let mut runs = Vec::new();
        if let Some(cad) = &spec.cad
            && let Some((_, _, doc)) = &compiler.mesh
            && let Some(bytes) = &doc.blob
        {
            let parts = crate::spec::parts::parts(cad, doc);
            fasteners::refine(
                &mut compiler.profiles,
                &mut spec.bodies,
                &parts,
                bytes,
                &self.constraints.motors,
            );
            if self.overrides.skip_shielded_fasteners {
                compiler.skipped =
                    shielding::filter(&mut spec.bodies, &parts, self, &mut compiler.hulls);
            }
            runs = crate::components::mechanical::chain::Run::detect(
                &spec,
                &parts,
                bytes,
                disabled,
                &mut compiler.routes,
            );
        }
        // Explicitly disabled mates and custom ratios take precedence over
        // a geometric match. Keep those original colliders and constraints.
        runs.retain(|run| {
            let [a, b] = run.joints.map(|i| spec.joints[i].id.as_str());
            self.constraints
                .gear_relations
                .iter()
                .filter(|rel| {
                    (rel.joint_a == a && rel.joint_b == b) || (rel.joint_a == b && rel.joint_b == a)
                })
                .all(|rel| {
                    spec.connections
                        .iter()
                        .find(|conn| conn.id == rel.id)
                        .and_then(|conn| conn.kind.signed_ratio_b_per_a())
                        .is_some_and(|ratio| {
                            (ratio - run.signs[0] * run.signs[1]).abs() <= f64::EPSILON
                        })
                })
        });
        spec.cad.as_mut().unwrap().chain_runs = runs;
        spec.validate_with_hulls(&mut compiler.hulls)?;
        Ok(spec)
    }
}

#[cfg(test)]
mod tests;
