use std::{
    fs,
    path::{Path, PathBuf},
};

use serde_json::{json, Value};

use super::{apply_description, Config, Project};

/// A Rust application directory is the project; metadata is optional.
pub fn manifest_for(path: &Path) -> PathBuf {
    if path.is_dir() || path.file_name().is_some_and(|n| n == "Cargo.toml") {
        let root = if path.is_dir() {
            path
        } else {
            path.parent().unwrap_or(Path::new("."))
        };
        root.join("ozton.json")
    } else {
        path.to_owned()
    }
}

/// Omit derived geometry and preserve explicit standalone settings across model changes.
pub fn metadata_value(p: &Project, path: &Path) -> Result<Value, crate::AnalysisError> {
    let mut value = serde_json::to_value(p)?;
    let root = path.parent().unwrap_or(Path::new("."));
    if ozton_robot_model::project_description_path(root).is_file() {
        if let Some(root_obj) = value.as_object_mut() {
            root_obj.remove("geometry_measured");
            if p.drive == Default::default() {
                root_obj.remove("drive");
            }
            if p.ports.is_empty() {
                root_obj.remove("ports");
            }
            if let Some(scene) = root_obj.get_mut("scene").and_then(Value::as_object_mut) {
                for key in [
                    "robot_width_m",
                    "robot_length_m",
                    "robot_height_m",
                    "robot_center_right_m",
                    "robot_center_forward_m",
                    "sensors",
                    "clockwise_heading",
                ] {
                    scene.remove(key);
                }
            }
        }
    }
    Ok(value)
}

pub fn load(path: &Path) -> Result<Project, crate::AnalysisError> {
    let path = manifest_for(path);
    let root = path.parent().unwrap_or(Path::new("."));
    let mut p: Project = if !path.exists() && path.file_name().is_some_and(|n| n == "ozton.json") {
        Project::new(crate::deploy::read_firmware(root)?.package)
    } else {
        serde_json::from_reader(fs::File::open(&path)?)?
    };
    attach_description(root, &mut p)?;
    p.validate()?;
    Ok(p)
}

fn attach_description(root: &Path, p: &mut Project) -> Result<(), crate::AnalysisError> {
    if let Some(bundle) = load_cad(root)? {
        apply_description(p, &bundle.description())?;
    }
    Ok(())
}

pub fn load_cad(
    root: &Path,
) -> Result<Option<ozton_robot_model::RobotCadBundle>, crate::AnalysisError> {
    use ozton_robot_model::RobotCadBundle;

    let directory = RobotCadBundle::bundle_dir_for_project(root);
    match directory.symlink_metadata() {
        Ok(_) => return Ok(Some(RobotCadBundle::load_from_dir(&directory, Some(root))?)),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }
    let path = root.join(super::starter::EMPTY_CAD_PATH);
    let cad = gltf::Gltf::open(&path).map_err(|error| {
        format!(
            "Hub requires project CAD. Open a project with cad/robot.ozcad or create a CAD project in Hub ({error})"
        )
    })?;
    if cad
        .default_scene()
        .is_none_or(|scene| scene.nodes().next().is_some())
    {
        return Err(format!("{} must contain an empty default scene", path.display()).into());
    }
    Ok(None)
}

pub fn read_scene(path: &Path) -> Result<Config, crate::AnalysisError> {
    if path.is_dir() || path.file_name().is_some_and(|name| name == "ozton.json") {
        return Ok(load(path)?.scene);
    }
    let data: Value = serde_json::from_reader(fs::File::open(path)?)?;
    let mut scene = if data.get("schema_version").is_some() {
        let p: Project = serde_json::from_value(data)?;
        p.validate()?;
        p.scene
    } else {
        serde_json::from_value(data)?
    };
    scene.validate()?;
    if let Some(dir) = &mut scene.asset_dir {
        let p = Path::new(dir.as_str());
        if p.is_relative() {
            *dir = path
                .parent()
                .unwrap_or(Path::new("."))
                .join(p)
                .to_string_lossy()
                .into_owned();
        }
    }
    Ok(scene)
}

pub fn init(root: &Path, name: String) -> Result<Value, crate::AnalysisError> {
    initialize(root, name, false)
}

/// Start with the working CAD, autonomous routine and controller mapping.
pub fn init_drivetrain(root: &Path, name: String) -> Result<Value, crate::AnalysisError> {
    initialize(root, name, true)
}

fn initialize(root: &Path, name: String, drivetrain: bool) -> Result<Value, crate::AnalysisError> {
    let mut p = Project::new(name);
    p.validate()?;
    let path = root.join("ozton.json");
    if path.exists() {
        return Err("Project metadata already exists".into());
    }
    let warnings = match fs::symlink_metadata(root.join("Cargo.toml")) {
        Ok(_) if drivetrain => {
            return Err("Choose an empty folder for the drivetrain example".into());
        }
        Ok(_) => {
            crate::deploy::read_firmware(root)?;
            attach_description(root, &mut p)?;
            for folder in ["runs", "cad"] {
                fs::create_dir_all(root.join(folder))?;
            }
            write_metadata(root, &p)?
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            super::starter::create(root, p, drivetrain)?
        }
        Err(e) => return Err(e.into()),
    };
    Ok(json!({"project": path, "warnings": warnings}))
}

/// Write the same metadata as a later save and report warnings for the actual robot.
pub(super) fn write_metadata(root: &Path, project: &Project) -> std::io::Result<Vec<String>> {
    let path = root.join("ozton.json");
    let warnings = project.validate().map_err(std::io::Error::other)?;
    let value = metadata_value(project, &path).map_err(std::io::Error::other)?;
    super::starter::write_new(&path, &serde_json::to_vec_pretty(&value)?)?;
    Ok(warnings)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::sdk;

    #[test]
    fn project_bindings_survive_attaching_and_refreshing_a_robot() {
        let directory = tempfile::tempdir().unwrap();
        let root = directory.path();
        let path = root.join("ozton.json");
        let mut metadata = serde_json::to_value(Project::new("Replay".into())).unwrap();
        metadata["drive"]["left_motor_ports"] = json!([4]);
        metadata["drive"]["wheel_per_motor_rev_by_port"] = json!({"4": 0.5});
        metadata["ports"] = json!({"4": "Lift"});
        metadata["cad"] = json!({
            "path": "arm.glb",
            "metres_per_unit": 0.001,
            "translation_right_forward_up_m": [0., 0., 0.],
            "rotation_xyzw": [0., 0., 0., 1.],
            "joints": {"wrist": {
                "motion": "rotation", "gltf_node": 1,
                "axis_right_forward_up": [0., 1., 0.]
            }}
        });
        metadata["simulation_replay_joints"] = json!({"rail": {
            "motion": "translation", "onshape_occurrence": ["arm", "slide"],
            "axis_right_forward_up": [0., 0., 1.], "position_at_rest": 0.25
        }});
        fs::write(&path, metadata.to_string()).unwrap();
        assert!(load(root)
            .unwrap_err()
            .to_string()
            .contains("Hub requires project CAD"));
        fs::create_dir(root.join("cad")).unwrap();
        fs::write(
            root.join(crate::project::starter::EMPTY_CAD_PATH),
            include_bytes!("starter/empty.gltf"),
        )
        .unwrap();
        let original = metadata_value(&load(root).unwrap(), &path).unwrap();
        let bundle = ozton_robot_model::BUNDLE_DIR;
        sdk::copy_bundle(
            &sdk::checkout()
                .join("examples/drivetrain-28002a")
                .join(bundle),
            &root.join(bundle),
        )
        .unwrap();
        let saved = metadata_value(&load(root).unwrap(), &path).unwrap();
        assert!(saved["scene"].get("robot_width_m").is_none());
        fs::write(&path, saved.to_string()).unwrap();
        let reopened = metadata_value(&load(root).unwrap(), &path).unwrap();
        for key in ["drive", "ports", "cad", "simulation_replay_joints"] {
            assert_eq!(reopened[key], original[key], "{key}");
        }
        fs::write(
            &path,
            serde_json::to_vec(&Project::new("New".into())).unwrap(),
        )
        .unwrap();
        let fresh = load(root).unwrap();
        assert!(fresh.ports.is_empty());
        let clean = metadata_value(&fresh, &path).unwrap();
        assert!(clean.get("ports").is_none());
        assert!(clean.get("drive").is_none());
    }
}
