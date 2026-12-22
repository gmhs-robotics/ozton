//! Onshape-URL-only bundle importer producing canonical `cad/robot.ozcad/` bundles
//! (`bundle.json`, `meshes.glb`, `constraints.json`, and preserved `overrides.json`).

use std::{
    collections::HashSet,
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

use ozton_sim_core::{
    BUNDLE_CONSTRAINTS_FILE, BUNDLE_MANIFEST_FILE, BUNDLE_MESHES_FILE, BUNDLE_OVERRIDES_FILE,
    BUNDLE_SCHEMA_VERSION, BundleManifest, CadConstraints, CadOverrides, OnshapeSource,
    RobotCadBundle,
};
use sha2::{Digest, Sha256};

use crate::{
    ImportError, ImportReport, ImportResult, OnshapeAssembly, OnshapeClient, OnshapeConfig,
    OnshapeRef, bodies, geometry, mechanisms, traversal,
};

pub struct PreparedImport {
    manifest: BundleManifest,
    constraints: CadConstraints,
    overrides: CadOverrides,
    glb: Vec<u8>,
    report: ImportReport,
    bundle_dir: PathBuf,
}

impl PreparedImport {
    /// Fetch and validate a live Onshape assembly URL, preparing an atomic install into
    /// `<project_root>/cad/robot.ozcad/`. Existing manual overrides in `overrides.json` are preserved.
    pub fn from_onshape(
        config: &OnshapeConfig,
        reference: &OnshapeRef,
        project_root: &Path,
    ) -> Result<Self, ImportError> {
        let client = OnshapeClient::new(config);
        let mut doc = client.get_assembly(reference)?;
        let microversion = doc.root_assembly.document_microversion.clone();
        let revision = reference.pin_workspace(&microversion)?;
        doc.root_assembly
            .document_id
            .clone_from(&reference.document_id);
        doc.root_assembly
            .element_id
            .clone_from(&reference.element_id);

        if let Ok(Some(elem_name)) = client.get_element_name(&revision) {
            doc.name = elem_name;
        }
        let mass_warning = match client.get_mass_properties(&revision) {
            Ok(properties) => {
                doc.mass_properties = properties;
                None
            }
            Err(error) => Some(format!(
                "Onshape assembly mass properties unavailable ({error}); using geometry estimates"
            )),
        };
        let glb = client.export_glb(&revision)?;
        let source = OnshapeSource {
            url: reference.canonical_url(&config.base_url),
            document_id: revision.document_id,
            wvm_type: revision.wvm_type,
            wvm_id: revision.wvm_id,
            microversion: if microversion.is_empty() {
                reference.wvm_id.clone()
            } else {
                microversion
            },
            element_id: revision.element_id,
        };
        let mut prepared = Self::from_onshape_snapshot(&doc, glb, source, project_root)?;
        prepared.report.warnings.extend(mass_warning);
        Ok(prepared)
    }

    /// Build a canonical bundle from an already-fetched Onshape REST snapshot (used internally
    /// for offline deterministic tests and cached fixture generation without repeating API calls).
    #[doc(hidden)]
    pub fn from_onshape_snapshot(
        doc: &OnshapeAssembly,
        glb: Vec<u8>,
        source: OnshapeSource,
        project_root: &Path,
    ) -> Result<Self, ImportError> {
        if !glb.starts_with(b"glTF") {
            return Err(ImportError::Invalid(
                "Expected a binary Onshape GLB export".into(),
            ));
        }
        let meshes = geometry::decode_gltf(&glb)?;
        let mut scene = traversal::traverse(doc, &meshes)?;
        let name = if !doc.name.trim().is_empty() {
            doc.name.trim().to_owned()
        } else if !doc.root_assembly.name.trim().is_empty() {
            doc.root_assembly.name.trim().to_owned()
        } else {
            "Onshape Robot".to_owned()
        };

        let built = bodies::build(&mut scene, doc, &meshes);
        let (constraints, mut report) = mechanisms::extract_constraints(&mut scene, built, &name);

        let occurrences: HashSet<&[String]> = constraints
            .bodies
            .iter()
            .flat_map(|b| b.occurrences.iter().map(Vec::as_slice))
            .collect();
        let matched = meshes
            .iter()
            .filter(|m| occurrences.contains(m.occurrence.as_slice()))
            .count();
        if matched == 0 {
            return Err(ImportError::Invalid(
                "Onshape GLB has no matching occurrence IDs for this assembly revision".into(),
            ));
        }
        if matched < meshes.len() {
            report.warnings.push(format!(
                "{matched} of {} GLB mesh instances matched assembly occurrences",
                meshes.len()
            ));
        }

        let bundle_dir = RobotCadBundle::bundle_dir_for_project(project_root);
        let overrides = load_preserved_overrides(&bundle_dir, &constraints, &mut report.warnings);

        let manifest = BundleManifest {
            schema_version: BUNDLE_SCHEMA_VERSION,
            name,
            onshape: source,
            meshes_file: BUNDLE_MESHES_FILE.to_owned(),
            meshes_sha256: format!("{:x}", Sha256::digest(&glb)),
            meshes_bytes: glb.len() as u64,
        };

        Ok(Self {
            manifest,
            constraints,
            overrides,
            glb,
            report,
            bundle_dir,
        })
    }

    pub fn report(&self) -> &ImportReport {
        &self.report
    }

    /// Atomically persist the canonical `cad/robot.ozcad/` bundle (meshes + constraints + overrides).
    pub fn save(self) -> Result<ImportResult, ImportError> {
        fs::create_dir_all(&self.bundle_dir)?;
        write_bytes_atomic(&self.bundle_dir.join(BUNDLE_MESHES_FILE), &self.glb)?;
        write_bytes_atomic(
            &self.bundle_dir.join(BUNDLE_CONSTRAINTS_FILE),
            &serde_json::to_vec_pretty(&self.constraints)?,
        )?;
        write_bytes_atomic(
            &self.bundle_dir.join(BUNDLE_OVERRIDES_FILE),
            &serde_json::to_vec_pretty(&self.overrides)?,
        )?;
        write_bytes_atomic(
            &self.bundle_dir.join(BUNDLE_MANIFEST_FILE),
            &serde_json::to_vec_pretty(&self.manifest)?,
        )?;

        let bundle = RobotCadBundle {
            manifest: self.manifest,
            constraints: self.constraints,
            overrides: self.overrides,
            bundle_dir: self.bundle_dir,
        };
        Ok(ImportResult {
            bundle,
            report: self.report,
        })
    }
}

fn load_preserved_overrides(
    bundle_dir: &Path,
    constraints: &CadConstraints,
    warnings: &mut Vec<String>,
) -> CadOverrides {
    let path = bundle_dir.join(BUNDLE_OVERRIDES_FILE);
    let mut ov: CadOverrides = match fs::read_to_string(&path) {
        Ok(text) => match serde_json::from_str(&text) {
            Ok(parsed) => parsed,
            Err(err) => {
                warnings.push(format!(
                    "Could not parse existing overrides.json ({err}); starting with fresh overrides"
                ));
                return CadOverrides::default();
            }
        },
        Err(err) if err.kind() == ErrorKind::NotFound => return CadOverrides::default(),
        Err(err) => {
            warnings.push(format!(
                "Could not read existing overrides.json ({err}); starting with fresh overrides"
            ));
            return CadOverrides::default();
        }
    };

    let motor_ids: HashSet<&str> = constraints.motors.iter().map(|m| m.id.as_str()).collect();
    let joint_ids: HashSet<&str> = constraints.joints.iter().map(|j| j.id.as_str()).collect();
    let rel_ids: HashSet<&str> = constraints
        .gear_relations
        .iter()
        .map(|r| r.id.as_str())
        .collect();
    let body_ids: HashSet<&str> = constraints.bodies.iter().map(|b| b.id.as_str()).collect();
    let sensor_ids: HashSet<&str> = constraints.sensors.iter().map(|s| s.id.as_str()).collect();

    ov.motor_assignments.retain(|mid, mov| {
        if !motor_ids.contains(mid.as_str()) {
            warnings.push(format!(
                "Dropped saved motor override for removed CAD motor '{mid}'"
            ));
            return false;
        }
        if let Some(Some(jid)) = &mov.joint_id
            && !joint_ids.contains(jid.as_str())
        {
            warnings.push(format!(
                "Cleared motor '{mid}' revolute override '{jid}' because that mate no longer exists"
            ));
            mov.joint_id = None;
        }
        true
    });
    ov.gear_relations.retain(|rid, _| rel_ids.contains(rid.as_str()));
    ov.wheel_friction.retain(|bid, _| body_ids.contains(bid.as_str()));
    ov.sensor_overrides.retain(|sid, _| sensor_ids.contains(sid.as_str()));
    for (id, band) in &ov.components.rubber_bands {
        let [a, b] = band.anchors.each_ref().map(|id| {
            constraints
                .connectors
                .iter()
                .find(|connector| connector.id == *id)
        });
        if !matches!((a, b), (Some(a), Some(b)) if a.body_id != b.body_id) {
            warnings.push(format!(
                "Review rubber band '{id}': its connectors are missing or now share a rigid body"
            ));
        }
    }
    ov.device_bindings.retain(|cid, dev| {
        let keep = motor_ids.contains(cid.as_str()) || sensor_ids.contains(cid.as_str());
        if !keep {
            warnings.push(format!(
                "Review Brain port binding for '{dev}': CAD component '{cid}' was removed"
            ));
        }
        keep
    });
    ov
}

fn write_bytes_atomic(path: &Path, bytes: &[u8]) -> Result<(), ImportError> {
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    let mut tmp = tempfile::NamedTempFile::new_in(dir)?;
    tmp.write_all(bytes)?;
    tmp.as_file().sync_all()?;
    tmp.persist(path).map_err(|err| err.error)?;
    Ok(())
}
