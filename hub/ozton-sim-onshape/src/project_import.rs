//! Validate CAD input before installing a portable project specification and model.
use std::{
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

use ozton_robot::Robot;
use sha2::{Digest, Sha256};

use crate::{
    ImportError, ImportResult, OnshapeAssembly, OnshapeClient, OnshapeConfig, OnshapeRef,
    SpecSource, geometry, import_assembly,
};

pub struct PreparedImport {
    result: ImportResult,
    glb: Option<Vec<u8>>,
}

impl PreparedImport {
    pub fn from_files(
        assembly: &Path,
        glb: Option<&Path>,
        robot_yaml: Option<&Path>,
    ) -> Result<Self, ImportError> {
        let doc = serde_json::from_slice(&fs::read(assembly)?)?;
        Self::prepare(&doc, glb.map(fs::read).transpose()?, robot_yaml)
    }

    pub fn from_onshape(
        config: &OnshapeConfig,
        reference: &OnshapeRef,
        robot_yaml: Option<&Path>,
    ) -> Result<Self, ImportError> {
        let client = OnshapeClient::new(config);
        let mut doc = client.get_assembly(reference)?;
        if let Ok(properties) = client.get_mass_properties(reference) {
            doc.mass_properties = properties;
        }
        let bytes = client.export_glb(reference)?;
        let mut import = Self::prepare(&doc, Some(bytes), robot_yaml)?;
        import.result.spec.source = SpecSource::Onshape {
            document_id: reference.document_id.clone(),
            wvm_type: reference.wvm_type.clone(),
            wvm_id: reference.wvm_id.clone(),
            element_id: reference.element_id.clone(),
        };
        Ok(import)
    }

    fn prepare(
        doc: &OnshapeAssembly,
        glb: Option<Vec<u8>>,
        robot_yaml: Option<&Path>,
    ) -> Result<Self, ImportError> {
        let robot = robot_yaml
            .map(Robot::read)
            .transpose()
            .map_err(ozton_sim_core::SpecError::from)?;
        let meshes = match &glb {
            Some(bytes) if bytes.starts_with(b"glTF") => geometry::decode_gltf(bytes, None)?,
            Some(_) => return Err(ImportError::Invalid("Expected a binary Onshape GLB".into())),
            None => Vec::new(),
        };
        let mut result = import_assembly(doc, &meshes, robot.as_ref())?;
        if glb.is_some() {
            let cad = result.spec.cad.as_ref().expect("assembly CAD metadata");
            let occurrences: std::collections::HashSet<_> = cad
                .body_occurrences
                .values()
                .flatten()
                .map(Vec::as_slice)
                .collect();
            let matched = meshes
                .iter()
                .filter(|mesh| occurrences.contains(mesh.occurrence.as_slice()))
                .count();
            if matched == 0 {
                return Err(ImportError::Invalid(
                    "The GLB has no matching Onshape occurrence IDs. Export both files from the same assembly revision.".into(),
                ));
            }
            if matched < meshes.len() {
                result.report.warnings.push(format!(
                    "{matched} of {} GLB mesh groups match assembly occurrences",
                    meshes.len()
                ));
            }
        }
        Ok(Self { result, glb })
    }

    pub fn into_result(self) -> ImportResult {
        self.result
    }

    pub fn save(mut self, spec_path: &Path) -> Result<ImportResult, ImportError> {
        let directory = spec_path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        fs::create_dir_all(directory)?;
        if let Some(bytes) = &self.glb {
            let cad = self
                .result
                .spec
                .cad
                .as_mut()
                .expect("assembly CAD metadata");
            cad.glb_path = install_glb(directory, bytes)?;
        }
        self.result.spec.write_json(spec_path)?;
        Ok(self.result)
    }
}

fn install_glb(project: &Path, bytes: &[u8]) -> Result<PathBuf, ImportError> {
    let asset = Path::new("cad").join(format!("assembly-{:x}.glb", Sha256::digest(bytes)));
    let directory = project.join("cad");
    fs::create_dir_all(&directory)?;
    let path = project.join(&asset);
    if !path.is_file() {
        let mut file = tempfile::NamedTempFile::new_in(directory)?;
        file.write_all(bytes)?;
        file.as_file().sync_all()?;
        match file.persist_noclobber(&path) {
            Ok(_) => return Ok(asset),
            Err(error) if error.error.kind() == ErrorKind::AlreadyExists => {}
            Err(error) => return Err(error.error.into()),
        }
    }
    if fs::read(&path)? != bytes {
        return Err(ImportError::Invalid(format!(
            "Existing CAD asset has different contents at {}",
            path.display()
        )));
    }
    Ok(asset)
}

#[cfg(test)]
mod tests;
