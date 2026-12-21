//! Validate CAD input before installing a portable project specification and model.
use std::{
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

use ozton_robot::Robot;
use ozton_sim_core::{SimRobotSpec, SpecError};
use sha2::{Digest, Sha256};

use crate::{
    ImportError, ImportResult, OnshapeAssembly, OnshapeClient, OnshapeConfig, OnshapeRef,
    SpecSource, geometry, import_with_wiring,
};

pub struct PreparedImport {
    result: ImportResult,
    glb: Option<Vec<u8>>,
    destination: Option<Destination>,
}

struct Destination {
    path: PathBuf,
    original: Option<Vec<u8>>,
}

impl Destination {
    fn read(path: &Path) -> Result<Option<Vec<u8>>, ImportError> {
        match fs::read(path) {
            Ok(bytes) => Ok(Some(bytes)),
            Err(error) if error.kind() == ErrorKind::NotFound => Ok(None),
            Err(source) => Err(SpecError::Io {
                path: path.into(),
                source,
            }
            .into()),
        }
    }

    fn load(path: &Path) -> Result<Self, ImportError> {
        Ok(Self {
            path: path.into(),
            original: Self::read(path)?,
        })
    }

    fn previous_spec(&self) -> Result<Option<SimRobotSpec>, ImportError> {
        let Some(bytes) = self.original.as_deref() else {
            return Ok(None);
        };
        let spec: SimRobotSpec = serde_json::from_slice(bytes).map_err(|error| {
            ImportError::Invalid(format!("Cannot read {}: {error}", self.path.display()))
        })?;
        spec.validate()?;
        Ok(Some(spec))
    }

    fn directory(&self) -> &Path {
        self.path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."))
    }
}

impl PreparedImport {
    pub fn from_files(
        assembly: &Path,
        glb: Option<&Path>,
        output_spec: Option<&Path>,
    ) -> Result<Self, ImportError> {
        let doc = serde_json::from_slice(&fs::read(assembly)?)?;
        Self::prepare(&doc, glb.map(fs::read).transpose()?, output_spec)
    }

    pub fn from_onshape(
        config: &OnshapeConfig,
        reference: &OnshapeRef,
        output_spec: Option<&Path>,
    ) -> Result<Self, ImportError> {
        let client = OnshapeClient::new(config);
        let mut doc = client.get_assembly(reference)?;
        let revision = reference.pin_workspace(&doc.root_assembly.document_microversion)?;
        doc.root_assembly
            .document_id
            .clone_from(&reference.document_id);
        doc.root_assembly
            .element_id
            .clone_from(&reference.element_id);
        let mass_warning = match client.get_mass_properties(&revision) {
            Ok(properties) => {
                doc.mass_properties = properties;
                None
            }
            Err(error) => Some(format!(
                "Onshape assembly mass properties are unavailable ({error}). Review estimated masses and moments of inertia before using the simulation."
            )),
        };
        let bytes = client.export_glb(&revision)?;
        let mut import = Self::prepare(&doc, Some(bytes), output_spec)?;
        import.result.report.warnings.extend(mass_warning);
        import.result.spec.source = SpecSource::Onshape {
            document_id: revision.document_id,
            wvm_type: revision.wvm_type,
            wvm_id: revision.wvm_id,
            element_id: revision.element_id,
        };
        Ok(import)
    }

    fn prepare(
        doc: &OnshapeAssembly,
        glb: Option<Vec<u8>>,
        output_spec: Option<&Path>,
    ) -> Result<Self, ImportError> {
        let destination = output_spec.map(Destination::load).transpose()?;
        let previous = destination
            .as_ref()
            .map(Destination::previous_spec)
            .transpose()?
            .flatten();
        let robot = destination
            .as_ref()
            .map(|destination| ozton_robot::source_path(destination.directory()))
            .filter(|path| path.is_file())
            .as_deref()
            .map(Robot::read)
            .transpose()
            .map_err(ozton_sim_core::SpecError::from)?;
        let meshes = match &glb {
            Some(bytes) if bytes.starts_with(b"glTF") => geometry::decode_gltf(bytes, None)?,
            Some(_) => return Err(ImportError::Invalid("Expected a binary Onshape GLB".into())),
            None => Vec::new(),
        };
        let mut result = import_with_wiring(doc, &meshes, robot.as_ref(), previous.as_ref())?;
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
        Ok(Self {
            result,
            glb,
            destination,
        })
    }

    pub fn into_result(self) -> ImportResult {
        self.result
    }

    pub fn save(mut self) -> Result<ImportResult, ImportError> {
        let destination = self.destination.take().ok_or_else(|| {
            ImportError::Invalid("Saving a CAD import requires an output specification path".into())
        })?;
        let directory = destination.directory();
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
        if Destination::read(&destination.path)? != destination.original {
            return Err(ImportError::Invalid(format!(
                "{} changed during import. Reimport to use the saved configuration.",
                destination.path.display()
            )));
        }
        self.result.spec.write_json(&destination.path)?;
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
