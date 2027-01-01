use std::{
    fs,
    io::{Cursor, Read},
    path::{Component as PathComponent, Path, PathBuf},
};

use serde::Deserialize;
use serde_json::{Value, json};

use crate::{
    DescriptionError,
    assembly::{ROBOT_FILE, ROBOT_VERSION},
};

const EXTENSION: &str = "OZTON_robot";

#[derive(Deserialize, Default)]
pub struct ProjectPaths {
    pub robot: Option<PathBuf>,
    pub runs: Option<PathBuf>,
}

impl ProjectPaths {
    pub fn read(root: &Path) -> Result<Self, DescriptionError> {
        #[derive(Deserialize)]
        struct Manifest {
            package: Package,
        }
        #[derive(Deserialize)]
        struct Package {
            metadata: Metadata,
        }
        #[derive(Deserialize)]
        struct Metadata {
            ozton: ProjectPaths,
        }
        let path = root.join("Cargo.toml");
        let source =
            fs::read_to_string(&path).map_err(|source| DescriptionError::Io { path, source })?;
        let manifest: Manifest = toml::from_str(&source)
            .map_err(|error| DescriptionError::Validation(format!("Cargo.toml: {error}")))?;
        let paths = manifest.package.metadata.ozton;
        for path in paths.robot.iter().chain(&paths.runs) {
            if !path
                .components()
                .any(|part| matches!(part, PathComponent::Normal(_)))
                || path
                    .components()
                    .any(|part| !matches!(part, PathComponent::Normal(_) | PathComponent::CurDir))
            {
                return Err(DescriptionError::Validation(format!(
                    "Expected project-relative path: {}",
                    path.display()
                )));
            }
        }
        if paths
            .robot
            .as_ref()
            .is_some_and(|path| path.extension().is_none_or(|ext| ext != "ozton"))
        {
            return Err(DescriptionError::Validation(
                "Robot description must be an .ozton file".into(),
            ));
        }
        Ok(paths)
    }

    pub fn robot_path(&self, root: &Path) -> PathBuf {
        root.join(self.robot.as_deref().unwrap_or(Path::new(ROBOT_FILE)))
    }

    pub fn runs_path(&self, root: &Path) -> PathBuf {
        root.join(self.runs.as_deref().unwrap_or(Path::new(".ozton/runs")))
    }
}

fn read_header(mut input: impl Read, len: u64) -> std::io::Result<(Value, usize)> {
    use std::io::Error;
    let mut header = [0u8; 20];
    input.read_exact(&mut header)?;
    let size = u32::from_le_bytes(header[8..12].try_into().map_err(Error::other)?);
    let json_len = u32::from_le_bytes(header[12..16].try_into().map_err(Error::other)?);
    if &header[..8] != b"glTF\x02\0\0\0"
        || &header[16..] != b"JSON"
        || u64::from(size) != len
        || !json_len.is_multiple_of(4)
        || u64::from(json_len) + 20 > len
    {
        return Err(Error::other("Invalid GLB 2.0 header or length"));
    }
    let mut body = Vec::new();
    input
        .by_ref()
        .take(json_len.into())
        .read_to_end(&mut body)?;
    let mut binary = [0; 8];
    input.read_exact(&mut binary)?;
    let size = u32::from_le_bytes(binary[..4].try_into().map_err(Error::other)?);
    if &binary[4..] != b"BIN\0"
        || size == 0
        || !size.is_multiple_of(4)
        || 28 + u64::from(json_len) + u64::from(size) != len
    {
        return Err(Error::other("Missing or truncated embedded CAD geometry"));
    }
    let root: Value = serde_json::from_slice(&body)?;
    let buffers = root["buffers"]
        .as_array()
        .ok_or_else(|| Error::other("Missing CAD buffer"))?;
    if buffers.len() != 1
        || buffers[0].get("uri").is_some()
        || buffers[0]["byteLength"]
            .as_u64()
            .is_none_or(|n| n == 0 || n > size.into() || u64::from(size) - n > 3)
    {
        return Err(Error::other(
            "The CAD mesh must be embedded in the robot document",
        ));
    }
    if root["nodes"].as_array().is_none_or(Vec::is_empty)
        || root["meshes"].as_array().is_none_or(Vec::is_empty)
    {
        return Err(Error::other("Robot requires a nonempty CAD assembly"));
    }
    Ok((root, json_len as usize + 20))
}

pub fn read(path: &Path) -> Result<Value, DescriptionError> {
    unpack(description(path)?)
}

pub fn description(path: &Path) -> Result<Value, DescriptionError> {
    let io = |source| DescriptionError::Io {
        path: path.to_owned(),
        source,
    };
    let file = fs::File::open(path).map_err(io)?;
    let len = file.metadata().map_err(io)?.len();
    let (mut root, _) = read_header(file, len).map_err(io)?;
    let model = root
        .get_mut("extensions")
        .and_then(|extensions| extensions.get_mut(EXTENSION))
        .ok_or_else(|| DescriptionError::Validation("Missing OZTON_robot extension".into()))?
        .take();
    if model["schema_version"] != ROBOT_VERSION {
        return Err(DescriptionError::Validation(
            "Unsupported robot description version".into(),
        ));
    }
    Ok(model)
}

pub fn encode(source: &[u8], description: Value) -> std::io::Result<Vec<u8>> {
    use std::io::Error;
    let (mut root, offset) = read_header(Cursor::new(source), source.len() as u64)?;
    if root.get("extensionsUsed").is_none() {
        root["extensionsUsed"] = json!([]);
    }
    let used = root["extensionsUsed"]
        .as_array_mut()
        .ok_or_else(|| Error::other("Invalid extensionsUsed"))?;
    if !used.iter().any(|name| name == EXTENSION) {
        used.push(json!(EXTENSION));
    }
    if root.get("extensions").is_none() {
        root["extensions"] = json!({});
    }
    root["extensions"]
        .as_object_mut()
        .ok_or_else(|| Error::other("Invalid GLB extensions"))?
        .insert(EXTENSION.into(), pack(description).map_err(Error::other)?);
    let mut output = b"glTF\x02\0\0\0\0\0\0\0\0\0\0\0JSON".to_vec();
    // Desktop dependency features can enable insertion order for serde_json.
    // The same assembly must serialize identically in all three workspaces.
    root.sort_all_objects();
    serde_json::to_writer(&mut output, &root)?;
    output.resize(output.len().next_multiple_of(4), b' ');
    let json_len = u32::try_from(output.len() - 20).map_err(Error::other)?;
    output[12..16].copy_from_slice(&json_len.to_le_bytes());
    output.extend_from_slice(&source[offset..]);
    let size = u32::try_from(output.len()).map_err(Error::other)?;
    output[8..12].copy_from_slice(&size.to_le_bytes());
    Ok(output)
}

use std::collections::BTreeMap;

use serde::Serialize;

#[derive(Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
struct Component {
    #[serde(skip_serializing_if = "Option::is_none")]
    device: Option<Value>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    properties: BTreeMap<String, Value>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    measurements: BTreeMap<String, Value>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    mechanics: BTreeMap<String, (usize, Value)>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    overrides: BTreeMap<String, Value>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    connections: BTreeMap<String, Vec<(usize, Value)>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    april_tag: Option<Value>,
}

const MECHANICS: &[&str] = &[
    "bodies",
    "wheels",
    "gears",
    "motors",
    "sensors",
    "rotational_dofs",
];
const OVERRIDES: &[&str] = &[
    "motor_assignments",
    "gear_relations",
    "wheel_friction",
    "sensor_overrides",
];

fn mechanical_owner(item: &Value) -> Result<String, DescriptionError> {
    if let Some(id) = item["id"].as_str() {
        return Ok(id.to_owned());
    }
    let path: Vec<String> = serde_json::from_value(item["occurrence"].clone())?;
    Ok(path
        .iter()
        .map(|s| s.replace('~', "~0").replace('/', "~1"))
        .collect::<Vec<_>>()
        .join("/"))
}

const PORT_FITS: &[&str] = &["motors", "ranges", "gyro_sigma_rad_s", "smart_ports"];

fn pack(mut model: Value) -> Result<Value, DescriptionError> {
    let mut components = BTreeMap::<String, Component>::new();
    let mut ports = BTreeMap::new();
    let devices = model["hardware"]["components"].take();
    for (id, device) in serde_json::from_value::<BTreeMap<String, Value>>(devices)? {
        if let Some(port) = device["smart_port"].as_u64() {
            ports.insert(port.to_string(), id.clone());
        }
        components.entry(id).or_default().device = Some(device);
    }
    let mechanical = &mut model["constraints"];
    for &kind in MECHANICS {
        let entries = mechanical
            .as_object_mut()
            .and_then(|map| map.remove(kind))
            .ok_or_else(|| DescriptionError::Validation(format!("Missing physical list {kind}")))?;
        for (index, item) in serde_json::from_value::<Vec<Value>>(entries)?
            .into_iter()
            .enumerate()
        {
            let id = mechanical_owner(&item)?;
            if components
                .entry(id.clone())
                .or_default()
                .mechanics
                .insert(kind.to_owned(), (index, item))
                .is_some()
            {
                return Err(DescriptionError::Validation(format!(
                    "Duplicate {kind} component {id}"
                )));
            }
        }
    }
    let mut shafts = BTreeMap::new();
    for (kind, owner) in [
        ("joints", "child_body"),
        ("gear_relations", "joint_a"),
        ("connectors", "body_id"),
    ] {
        let Some(values) = mechanical.get_mut(kind) else {
            continue;
        };
        for (index, item) in serde_json::from_value::<Vec<Value>>(values.take())?
            .into_iter()
            .enumerate()
        {
            let target = item[owner]
                .as_str()
                .ok_or_else(|| DescriptionError::Validation(format!("Missing {owner}")))?;
            let id = shafts
                .get(target)
                .cloned()
                .unwrap_or_else(|| target.to_owned());
            if kind == "joints"
                && let Some(joint) = item["id"].as_str()
            {
                shafts.insert(joint.to_owned(), id.clone());
            }
            components
                .entry(id)
                .or_default()
                .connections
                .entry(kind.into())
                .or_default()
                .push((index, item));
        }
    }
    for &kind in OVERRIDES {
        if let Some(entries) = model["configuration"]
            .as_object_mut()
            .and_then(|map| map.remove(kind))
        {
            for (id, value) in serde_json::from_value::<BTreeMap<String, Value>>(entries)? {
                components
                    .entry(id)
                    .or_default()
                    .overrides
                    .insert(kind.into(), value);
            }
        }
    }
    if let Some(settings) = model["configuration"]
        .get_mut("components")
        .and_then(Value::as_object_mut)
    {
        for (family, items) in settings {
            if let Some(items) = items.as_object_mut() {
                for (id, properties) in std::mem::take(items) {
                    components
                        .entry(id)
                        .or_default()
                        .properties
                        .insert(family.clone(), properties);
                }
            }
        }
    }
    if let Some(settings) = model["configuration"]
        .get_mut("components")
        .and_then(Value::as_object_mut)
    {
        settings.retain(|_, v| v.as_object().is_none_or(|obj| !obj.is_empty()));
    }
    if let Some(fits) = model.get_mut("calibration").and_then(Value::as_object_mut) {
        for (kind, entries) in fits {
            if let Some(items) = entries.as_object_mut() {
                for (key, value) in std::mem::take(items) {
                    let owner = if PORT_FITS.contains(&kind.as_str()) {
                        ports
                            .get(&key)
                            .ok_or_else(|| {
                                DescriptionError::Validation(format!(
                                    "Unwired calibration port {key}"
                                ))
                            })?
                            .clone()
                    } else {
                        key
                    };
                    components
                        .entry(owner)
                        .or_default()
                        .measurements
                        .insert(kind.clone(), value);
                }
            }
        }
    }
    if let Some(fits) = model.get_mut("calibration").and_then(Value::as_object_mut) {
        fits.retain(|_, v| !v.is_object());
    }
    if let Some(tags) = model.get_mut("robot_tags").and_then(Value::as_array_mut) {
        for tag in std::mem::take(tags) {
            let id = format!("tag:{}", tag["id"]);
            if !tag["id"].is_u64()
                || components
                    .entry(id)
                    .or_default()
                    .april_tag
                    .replace(tag)
                    .is_some()
            {
                return Err(DescriptionError::Validation(
                    "Invalid or repeated AprilTag ID".into(),
                ));
            }
        }
    }
    if let Some(root) = model.as_object_mut() {
        root.remove("robot_tags");
        if let Some(constraints) = root.get_mut("constraints").and_then(Value::as_object_mut) {
            for key in ["joints", "gear_relations", "connectors"] {
                constraints.remove(key);
            }
        }
        if let Some(hardware) = root.get_mut("hardware").and_then(Value::as_object_mut) {
            hardware.remove("components");
        }
    }
    model["components"] = serde_json::to_value(components)?;
    Ok(model)
}

fn unpack(mut model: Value) -> Result<Value, DescriptionError> {
    let invalid = |key: &str| DescriptionError::Validation(format!("Invalid robot field {key}"));
    for key in ["hardware", "constraints", "configuration"] {
        if !model[key].is_object() {
            return Err(invalid(key));
        }
    }
    if model["calibration"].is_object()
        && model["calibration"]
            .as_object()
            .is_some_and(|map| map.values().any(|v| v.is_object()))
    {
        return Err(invalid("calibration"));
    }
    if !model["calibration"].is_null() && !model["calibration"].is_object() {
        return Err(invalid("calibration"));
    }
    if !model["configuration"]["components"].is_null()
        && !model["configuration"]["components"].is_object()
    {
        return Err(invalid("components"));
    }
    let entries = model
        .as_object_mut()
        .and_then(|map| map.remove("components"))
        .ok_or_else(|| invalid("components"))?;
    let components = serde_json::from_value::<BTreeMap<String, Component>>(entries)?;
    let mut mechanical = BTreeMap::<String, Vec<(usize, Value)>>::new();
    let mut connections = BTreeMap::<String, Vec<(usize, Value)>>::new();
    let mut tags = Vec::new();
    let mut devices = BTreeMap::new();
    for (id, component) in components {
        for (kind, (index, item)) in component.mechanics {
            if !MECHANICS.contains(&kind.as_str()) || mechanical_owner(&item)? != id {
                return Err(invalid(&kind));
            }
            mechanical.entry(kind).or_default().push((index, item));
        }
        for (kind, value) in component.overrides {
            if !OVERRIDES.contains(&kind.as_str())
                || (!model["configuration"][&kind].is_null()
                    && !model["configuration"][&kind].is_object())
            {
                return Err(invalid(&kind));
            }
            model["configuration"][&kind][&id] = value;
        }
        for (kind, entries) in component.connections {
            if !["joints", "gear_relations", "connectors"].contains(&kind.as_str()) {
                return Err(invalid(&kind));
            }
            connections.entry(kind).or_default().extend(entries);
        }
        for (kind, value) in component.measurements {
            let key = if PORT_FITS.contains(&kind.as_str()) {
                let Some(port) = component
                    .device
                    .as_ref()
                    .and_then(|device| device["smart_port"].as_u64())
                else {
                    return Err(invalid(&id));
                };
                port.to_string()
            } else {
                id.clone()
            };
            let field = &model["calibration"][&kind];
            if !field.is_null() && !field.is_object() {
                return Err(invalid(&kind));
            }
            model["calibration"][&kind][&key] = value;
        }
        if let Some(device) = component.device {
            devices.insert(id.clone(), device);
        }
        if let Some(tag) = component.april_tag {
            tags.push(tag);
        }
        for (kind, properties) in component.properties {
            let field = &model["configuration"]["components"][&kind];
            if !field.is_null() && !field.is_object() {
                return Err(invalid(&kind));
            }
            model["configuration"]["components"][&kind][&id] = properties;
        }
    }
    for &kind in MECHANICS {
        if model["constraints"].get(kind).is_some() {
            return Err(invalid(kind));
        }
        let mut entries = mechanical.remove(kind).unwrap_or_default();
        entries.sort_by_key(|(index, _)| *index);
        model["constraints"][kind] =
            Value::Array(entries.into_iter().map(|(_, item)| item).collect());
    }
    for kind in ["joints", "gear_relations", "connectors"] {
        if model["constraints"].get(kind).is_some() {
            return Err(invalid(kind));
        }
        let mut entries = connections.remove(kind).unwrap_or_default();
        entries.sort_by_key(|(index, _)| *index);
        model["constraints"][kind] =
            Value::Array(entries.into_iter().map(|(_, value)| value).collect());
    }
    // Older documents stored dimensions on the profile and lever arms on components.
    if let Some(profile) = model.get_mut("calibration").and_then(Value::as_object_mut) {
        profile.remove("drive_diameter_m");
        profile.remove("track_width_m");
        profile.remove("wheel_lever_m");
    }
    model["hardware"]["components"] = serde_json::to_value(devices)?;
    model["robot_tags"] = Value::Array(tags);
    Ok(model)
}

#[test]
fn legacy_geometry_measurements_are_retired_on_load() {
    let mut model = unpack(json!({
        "hardware": {}, "constraints": {}, "configuration": {},
        "calibration": {
            "drive_diameter_m": 0.049784,
            "track_width_m": 0.345,
            "battery_resistance_ohm": 0.08
        },
        "components": {"0": {"measurements": {"wheel_lever_m": -0.032}}}
    }))
    .unwrap();
    let profile: crate::calibration::Calibration =
        serde_json::from_value(model["calibration"].take()).unwrap();
    assert_eq!(
        profile,
        crate::calibration::Calibration {
            battery_resistance_ohm: Some(0.08),
            ..Default::default()
        }
    );
}
