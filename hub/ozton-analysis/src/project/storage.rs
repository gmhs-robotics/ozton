use std::{
    fs,
    path::{Path, PathBuf},
};

use ozton_robot::document::ProjectPaths;
use ozton_robot_model::RobotCadBundle;
use serde_json::{json, Value};

use super::{apply_description, Config, Project};

pub fn manifest_for(path: &Path) -> PathBuf {
    if path.is_dir() {
        path.join("Cargo.toml")
    } else {
        path.to_owned()
    }
}

pub fn runs_dir(root: &Path) -> PathBuf {
    ProjectPaths::read(root).unwrap_or_default().runs_path(root)
}

pub fn load(path: &Path) -> Result<Project, crate::AnalysisError> {
    let path = manifest_for(path);
    if path.file_name().is_none_or(|name| name != "Cargo.toml") {
        return Err("Open the project Cargo.toml".into());
    }
    let root = path.parent().unwrap_or(Path::new("."));
    let firmware = crate::deploy::read_firmware(root)?;
    let mut project = Project::new(firmware.package);
    let manifest: toml::Table = toml::from_str(&fs::read_to_string(&path)?)?;
    let bundle = RobotCadBundle::load_from_project(root)?;
    project.game =
        ozton_simulator::games::ProjectGame::read(root).map_err(|error| error.to_string())?;
    project.scene.set_game(project.game);
    project.firmware.slot = Some(firmware.slot);
    project.firmware.cold_upload = Some(!firmware.differential);
    project.firmware.logging = Some(false);
    if let Some(features) = manifest
        .get("features")
        .and_then(|table| table.get("default"))
        .and_then(toml::Value::as_array)
    {
        for feature in features.iter().filter_map(toml::Value::as_str) {
            if feature == "logging" {
                project.firmware.logging = Some(true);
            } else {
                project.firmware.features.push(feature.into());
            }
        }
    }
    project.robot_tags = serde_json::from_value(Value::Array(bundle.robot_tags.clone()))?;
    project.calibration = bundle.calibration.clone();
    apply_description(&mut project, &bundle.description())?;
    project.validate()?;
    Ok(project)
}

pub fn save_manifest(project: &Project, path: &Path) -> Result<(), crate::AnalysisError> {
    use std::io::Write;

    use toml_edit::{value, Array, DocumentMut};
    project.validate()?;
    let original = fs::read_to_string(path)?;
    let mut manifest = original
        .parse::<DocumentMut>()
        .map_err(|error| error.to_string())?;
    let package = &mut manifest["package"];
    if package["name"].as_str() != Some(&project.name) {
        package["name"] = value(&project.name);
    }
    let metadata = &mut package["metadata"];
    if metadata["ozton"]["game"].as_str() != Some(project.game.id()) {
        metadata["ozton"]["game"] = value(project.game.id());
    }
    let previous_slot = metadata
        .get("v5")
        .and_then(|v| v.get("slot"))
        .and_then(|v| v.as_integer())
        .unwrap_or(1);
    if let Some(slot) = project
        .firmware
        .slot
        .filter(|slot| previous_slot != i64::from(*slot))
    {
        metadata["v5"]["slot"] = value(i64::from(slot));
    }
    if let Some(cold) = project.firmware.cold_upload {
        let differential = metadata
            .get("v5")
            .and_then(|v| v.get("upload-strategy"))
            .and_then(|v| v.as_str())
            == Some("differential");
        if cold == differential {
            metadata["v5"]["upload-strategy"] =
                value(if cold { "monolith" } else { "differential" });
        }
    }
    let mut features = project.firmware.features.clone();
    if project.firmware.logging == Some(true) {
        features.push("logging".into());
    }
    let old = manifest
        .get("features")
        .and_then(|table| table.get("default"))
        .and_then(|list| list.as_array());
    if !old
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str())
        .eq(features.iter().map(String::as_str))
    {
        manifest["features"]["default"] = value(features.iter().collect::<Array>());
    }
    let rendered = manifest.to_string();
    if rendered != original {
        let mut file = tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
        file.write_all(rendered.as_bytes())?;
        file.as_file().sync_all()?;
        if fs::read_to_string(path)? != original {
            return Err("Cargo.toml changed during save".into());
        }
        file.persist(path).map_err(|error| error.error)?;
    }
    Ok(())
}

pub fn load_cad(root: &Path) -> Result<RobotCadBundle, crate::AnalysisError> {
    Ok(RobotCadBundle::load_from_project(root)?)
}

pub fn read_scene(path: &Path) -> Result<Config, crate::AnalysisError> {
    if path.is_dir() || path.file_name().is_some_and(|name| name == "Cargo.toml") {
        return Ok(load(path)?.scene);
    }
    let mut scene: Config = serde_json::from_reader(fs::File::open(path)?)?;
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
    let path = root.join("Cargo.toml");
    super::starter::create(root, &name)?;
    let warnings = load(root)?.validate()?;
    Ok(json!({"project":path,"warnings":warnings}))
}

#[test]
fn starter_round_trip_keeps_cargo_and_the_physical_model_separate(
) -> Result<(), crate::AnalysisError> {
    let dir = tempfile::tempdir()?;
    let root = dir.path();
    init(root, "Demo".into())?;
    let path = root.join("Cargo.toml");
    let model = root.join("robot.ozton");
    let original = fs::read(&model)?;
    let mut project = load(&path)?;
    project.firmware.slot = Some(4);
    project.firmware.logging = Some(true);
    save_manifest(&project, &path)?;
    let reopened = load(root)?;
    assert_eq!(project.firmware, reopened.firmware);
    let mut bundle = load_cad(root)?;
    bundle.save()?;
    assert!(original == fs::read(&model)?);
    bundle.overrides.start_poses.clear();
    bundle.save_setup(root)?;
    bundle.save()?;
    assert!(original == fs::read(&model)?);
    let physical = ozton_robot::document::description(&model)?;
    assert!(physical["constraints"].get("joints").is_none());
    assert!(physical["components"]
        .as_object()
        .is_some_and(|m| m.values().any(|v| v["connections"]["joints"].is_array())));
    for reserved in ["firmware", "simulation", "start_poses", "fidelity", "goals"] {
        assert!(
            physical.get(reserved).is_none() && physical["configuration"].get(reserved).is_none()
        );
    }
    fs::write(&model, &original[..original.len() / 2])?;
    assert!(load(root).is_err());
    fs::remove_file(model)?;
    assert!(load(root).is_err());
    Ok(())
}
