use std::{fs, io, path::Path};

use ozton_analysis::project::{Cad, Project};

use crate::models::RobotModel;

pub(super) fn import_glb(root: &Path, source: &Path, project: &Project) -> Result<Cad, String> {
    let root = root.canonicalize().map_err(|e| e.to_string())?;
    let source = source.canonicalize().map_err(|e| e.to_string())?;
    let mut cad = Cad {
        path: source.clone(),
        metres_per_unit: 1.0,
        translation_right_forward_up_m: [0.0; 3],
        rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        joints: Default::default(),
    };
    if let Ok(local) = source.strip_prefix(&root) {
        RobotModel::load(&cad, &project.scene, &root)?;
        cad.path = local.to_owned();
    } else {
        let directory = root.join("cad");
        fs::create_dir_all(&directory).map_err(|e| e.to_string())?;
        let stem = source
            .file_stem()
            .and_then(|name| name.to_str())
            .unwrap_or("robot");
        let mut file = tempfile::Builder::new()
            .prefix(&format!("{stem}-"))
            .suffix(".glb")
            .tempfile_in(directory)
            .map_err(|e| e.to_string())?;
        let mut input = fs::File::open(source).map_err(|e| e.to_string())?;
        io::copy(&mut input, &mut file).map_err(|e| e.to_string())?;
        file.as_file().sync_all().map_err(|e| e.to_string())?;
        cad.path = file.path().to_owned();
        RobotModel::load(&cad, &project.scene, &root)?;
        let (_, path) = file.keep().map_err(|e| e.to_string())?;
        cad.path = path
            .strip_prefix(root)
            .map_err(|e| e.to_string())?
            .to_owned();
    }
    Ok(cad)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn external_model_is_copied_as_a_relative_reference() {
        let directory = tempfile::tempdir().unwrap();
        let source = directory.path().join("robot.glb");
        let root = directory.path().join("project");
        fs::create_dir(&root).unwrap();
        let glb = include_bytes!("../../models/cup.glb");
        fs::write(&source, glb).unwrap();

        let cad = import_glb(&root, &source, &Project::new("Test".into())).unwrap();
        fs::remove_file(source).unwrap();

        assert!(cad.path.starts_with("cad"));
        assert_eq!(fs::read(root.join(cad.path)).unwrap(), glb);
    }

    #[test]
    fn rejected_glb_is_not_left_in_the_project() {
        let directory = tempfile::tempdir().unwrap();
        let source = directory.path().join("invalid.glb");
        let root = directory.path().join("project");
        fs::create_dir(&root).unwrap();
        fs::write(&source, "invalid GLB").unwrap();

        assert!(import_glb(&root, &source, &Project::new("Test".into())).is_err());
        assert!(fs::read_dir(root.join("cad")).unwrap().next().is_none());
    }
}
