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
        let original = metadata_value(&load(root).unwrap(), &path).unwrap();
        for source in ["robot.yaml", "cad"] {
            if source == "robot.yaml" {
                fs::write(
                    root.join(source),
                    "name: Rig
geometry: {left: 6 in, right: 6 in, front: 6 in, rear: 6 in, tracking_origin: [0 m, 0 m, 0 m]}
devices:
  motor: {port: 4, kind: motor, gearset: green}",
                )
                .unwrap();
            } else {
                let bundle = ozton_robot_model::BUNDLE_DIR;
                fs::create_dir(root.join("cad")).unwrap();
                sdk::copy_bundle(
                    &sdk::checkout()
                        .join("examples/drivetrain-28002a")
                        .join(bundle),
                    &root.join(bundle),
                )
                .unwrap();
            }
            let saved = metadata_value(&load(root).unwrap(), &path).unwrap();
            assert!(saved["scene"].get("robot_width_m").is_none());
            fs::write(&path, saved.to_string()).unwrap();
            let reopened = metadata_value(&load(root).unwrap(), &path).unwrap();
            for key in ["drive", "ports", "cad", "simulation_replay_joints"] {
                assert_eq!(reopened[key], original[key], "{source} {key}");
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
            fs::write(&path, saved.to_string()).unwrap();
        }
    }
}
