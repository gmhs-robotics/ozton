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

/// Only IDE/display metadata is persisted when the robot model owns hardware.
pub fn metadata_value(p: &Project, path: &Path) -> Result<Value, crate::AnalysisError> {
    let mut value = serde_json::to_value(p)?;
    let root = path.parent().unwrap_or(Path::new("."));
    if ozton_robot_model::project_description_path(root).is_file() {
        if let Some(root_obj) = value.as_object_mut() {
            for key in ["drive", "ports", "geometry_measured"] {
                root_obj.remove(key);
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
        Project::new(crate::deploy::discover(root)?.package)
    } else {
        serde_json::from_reader(fs::File::open(&path)?)?
    };
    attach_description(root, &mut p)?;
    p.validate()?;
    Ok(p)
}

fn attach_description(root: &Path, p: &mut Project) -> Result<(), crate::AnalysisError> {
    if ozton_robot_model::project_description_path(root).is_file() {
        let robot = ozton_robot_model::load_project_description(root)?;
        apply_description(p, &robot)?;
    }
    Ok(())
}

pub fn read_scene(path: &Path) -> Result<Config, crate::AnalysisError> {
    if path.is_dir()
        || path
            .file_name()
            .is_some_and(|v| v == "robot.yaml" || v == "ozton.json")
    {
        let root = if path.is_dir() {
            path
        } else {
            path.parent().unwrap_or(Path::new("."))
        };
        if ozton_robot_model::project_description_path(root).is_file() {
            return Ok(load(root)?.scene);
        }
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
            return Err("Choose an empty folder for the drivetrain example".into())
        }
        Ok(_) => {
            crate::deploy::discover(root)?;
            attach_description(root, &mut p)?;
            for folder in ["runs", "cad"] {
                fs::create_dir_all(root.join(folder))?;
            }
            super::starter::add_empty_cad_if_missing(root)?;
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
