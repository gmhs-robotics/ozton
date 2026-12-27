//! Lean YAML robot physical description (geometry, devices, and sensor mounts).

pub mod ozcad;
pub mod units;

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};
use thiserror::Error;
pub use units::{Angle, Length, UnitError};

const DEFAULT_SCHEMA_VERSION: u32 = 1;
const fn default_schema_version() -> u32 {
    DEFAULT_SCHEMA_VERSION
}

const RESERVED_FIELDS: &[&str] = &[
    "display",
    "controller",
    "partner_controller",
    "footprint",
    "tracking_origin",
    "ports",
];

#[derive(Debug, Error)]
pub enum DescriptionError {
    #[error("failed to read robot model at {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("invalid JSON syntax: {0}")]
    Json(#[from] serde_json::Error),
    #[error("invalid YAML syntax: {0}")]
    Yaml(#[from] serde_yaml_ng::Error),
    #[error("{0}")]
    Validation(String),
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Mount {
    pub right: Length,
    pub forward: Length,
    pub up: Length,
    pub yaw: Angle,
}

impl Mount {
    pub fn xyz(self) -> [f64; 3] {
        [self.right.metres(), self.forward.metres(), self.up.metres()]
    }

    pub fn rebased_xyz(self, origin: [Length; 3]) -> [f64; 3] {
        [
            self.right.metres() - origin[0].metres(),
            self.forward.metres() - origin[1].metres(),
            self.up.metres() - origin[2].metres(),
        ]
    }

    fn valid(self) -> bool {
        self.xyz().iter().all(|v| v.is_finite()) && self.yaw.radians().is_finite()
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MotorKind {
    Red,
    Green,
    Blue,
    Exp,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DeviceKind {
    Radio,
    Motor,
    Rotation,
    Inertial,
    Distance,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Device {
    pub port: u8,
    pub kind: DeviceKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gearset: Option<MotorKind>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub reversed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount: Option<Mount>,
}

const fn is_false(v: &bool) -> bool {
    !*v
}

impl Device {
    pub fn display_label(&self, name: &str) -> String {
        if let Some(label) = &self.label {
            return label.clone();
        }
        let mut out = String::with_capacity(name.len());
        for (idx, part) in name.split('_').filter(|s| !s.is_empty()).enumerate() {
            if idx > 0 {
                out.push(' ');
            }
            let mut chars = part.chars();
            if let Some(first) = chars.next() {
                if idx == 0 {
                    out.extend(first.to_uppercase());
                } else {
                    out.push(first);
                }
                out.push_str(chars.as_str());
            }
        }
        out
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Geometry {
    pub left: Length,
    pub right: Length,
    pub rear: Length,
    pub front: Length,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height: Option<Length>,
    pub tracking_origin: [Length; 3],
}

impl Geometry {
    pub fn size(&self) -> [f64; 2] {
        [
            self.left.metres() + self.right.metres(),
            self.rear.metres() + self.front.metres(),
        ]
    }

    pub fn center(&self) -> [f64; 2] {
        [
            (self.right.metres() - self.left.metres()) * 0.5 - self.tracking_origin[0].metres(),
            (self.front.metres() - self.rear.metres()) * 0.5 - self.tracking_origin[1].metres(),
        ]
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Robot {
    #[serde(default = "default_schema_version")]
    pub schema_version: u32,
    pub name: String,
    pub geometry: Geometry,
    pub devices: BTreeMap<String, Device>,
}

impl Robot {
    pub fn draft(name: String) -> Self {
        Self {
            schema_version: DEFAULT_SCHEMA_VERSION,
            name,
            geometry: Geometry {
                left: Length::In(7.0),
                right: Length::In(7.0),
                rear: Length::In(7.0),
                front: Length::In(7.0),
                height: None,
                tracking_origin: [Length::ZERO; 3],
            },
            devices: BTreeMap::new(),
        }
    }

    pub fn parse(source: &str) -> Result<Self, DescriptionError> {
        let robot: Self = serde_yaml_ng::from_str(source)?;
        robot.validate()?;
        Ok(robot)
    }

    pub fn read(path: &Path) -> Result<Self, DescriptionError> {
        let text = fs::read_to_string(path).map_err(|source| DescriptionError::Io {
            path: path.to_path_buf(),
            source,
        })?;
        Self::parse(&text)
    }

    pub fn to_yaml(&self) -> Result<String, DescriptionError> {
        self.validate()?;
        Ok(serde_yaml_ng::to_string(self)?)
    }

    pub fn validate(&self) -> Result<(), DescriptionError> {
        if self.schema_version != DEFAULT_SCHEMA_VERSION {
            return Err(DescriptionError::Validation(format!(
                "unsupported schema_version {}; expected {}",
                self.schema_version, DEFAULT_SCHEMA_VERSION
            )));
        }
        self.validate_model()?;
        for name in self.devices.keys() {
            if !is_valid_ident(name) || RESERVED_FIELDS.contains(&name.as_str()) {
                return Err(DescriptionError::Validation(format!(
                    "device key '{name}' must be a valid Rust identifier and not a reserved Hardware field"
                )));
            }
        }
        Ok(())
    }

    /// Validate physical data independently of the YAML format and its Rust field names.
    pub fn validate_model(&self) -> Result<(), DescriptionError> {
        if self.name.trim().is_empty() {
            return Err(DescriptionError::Validation(
                "robot name must not be empty".into(),
            ));
        }
        self.validate_geometry()?;
        self.validate_devices()
    }

    fn validate_geometry(&self) -> Result<(), DescriptionError> {
        let g = &self.geometry;
        let sides = [g.left, g.right, g.rear, g.front];
        if !sides
            .iter()
            .all(|v| v.metres().is_finite() && v.metres() >= 0.0)
            || !g.size().iter().all(|v| v.is_finite() && *v > 0.0)
        {
            return Err(DescriptionError::Validation(
                "geometry extents must be finite, non-negative, and yield non-zero chassis size"
                    .into(),
            ));
        }
        if !g.tracking_origin.iter().all(|v| v.metres().is_finite())
            || g.tracking_origin[2].metres() != 0.0
        {
            return Err(DescriptionError::Validation(
                "tracking_origin must be finite with z (up) == 0".into(),
            ));
        }
        if let Some(height) = g.height {
            let h = height.metres();
            if !h.is_finite() || h <= 0.0 {
                return Err(DescriptionError::Validation(
                    "geometry.height must be finite and positive".into(),
                ));
            }
        }
        Ok(())
    }

    fn validate_devices(&self) -> Result<(), DescriptionError> {
        let mut ports = BTreeSet::new();
        for (name, dev) in &self.devices {
            if name.trim().is_empty() {
                return Err(DescriptionError::Validation(
                    "component ID must not be empty".into(),
                ));
            }
            if !(1..=21).contains(&dev.port) {
                return Err(DescriptionError::Validation(format!(
                    "device '{name}' has invalid port {} (must be 1..=21)",
                    dev.port
                )));
            }
            if !ports.insert(dev.port) {
                return Err(DescriptionError::Validation(format!(
                    "duplicate port {} on device '{name}'",
                    dev.port
                )));
            }
            if dev.label.as_ref().is_some_and(|l| l.trim().is_empty()) {
                return Err(DescriptionError::Validation(format!(
                    "device '{name}' has an empty label"
                )));
            }
            if let Some(mount) = dev.mount
                && (!mount.valid() || mount.up.metres() < 0.0)
            {
                return Err(DescriptionError::Validation(format!(
                    "device '{name}' has an invalid mount (coordinates must be finite with up >= 0)"
                )));
            }
            match dev.kind {
                DeviceKind::Motor => {
                    if dev.gearset.is_none() {
                        return Err(DescriptionError::Validation(format!(
                            "motor '{name}' must specify gearset (red, green, blue, or exp)"
                        )));
                    }
                }
                DeviceKind::Rotation => {
                    if dev.gearset.is_some() {
                        return Err(DescriptionError::Validation(format!(
                            "rotation sensor '{name}' must not specify gearset"
                        )));
                    }
                }
                DeviceKind::Radio | DeviceKind::Inertial | DeviceKind::Distance => {
                    if dev.gearset.is_some() || dev.reversed {
                        return Err(DescriptionError::Validation(format!(
                            "device '{name}' of kind {:?} does not support gearset or reversed",
                            dev.kind
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}

fn is_valid_ident(s: &str) -> bool {
    let mut bytes = s.bytes();
    bytes
        .next()
        .is_some_and(|b| b.is_ascii_alphabetic() || b == b'_')
        && bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_')
        && s != "_"
}

pub fn source_path(root: &Path) -> PathBuf {
    root.join("robot.yaml")
}

#[cfg(test)]
mod tests {
    use super::*;

    const OVERRIDE_YAML: &str = include_str!("../fixtures/override/robot.yaml");

    #[test]
    fn parses_override_yaml_with_units() {
        let robot = Robot::parse(OVERRIDE_YAML).expect("valid override robot.yaml");
        assert_eq!(robot.name, "Override");
        assert_eq!(robot.devices.len(), 19);
        assert!((robot.geometry.left.metres() - 7.55 * 0.0254).abs() < 1e-12);
        let imu = &robot.devices["imu"];
        assert_eq!(imu.port, 15);
        assert_eq!(imu.display_label("left_range"), "Left range");
    }

    #[test]
    fn rejects_duplicate_ports_and_reserved_names() {
        let bad_port = "
name: Test
geometry:
  left: 7 in
  right: 7 in
  rear: 7 in
  front: 7 in
  tracking_origin: [0 in, 0 in, 0 in]
devices:
  a: { port: 1, kind: radio }
  b: { port: 1, kind: inertial }
";
        assert!(Robot::parse(bad_port).is_err());

        let reserved = "
name: Test
geometry:
  left: 7 in
  right: 7 in
  rear: 7 in
  front: 7 in
  tracking_origin: [0 in, 0 in, 0 in]
devices:
  controller: { port: 1, kind: radio }
";
        assert!(Robot::parse(reserved).is_err());
    }

    #[test]
    fn roundtrips_yaml_cleanly() {
        let robot = Robot::parse(OVERRIDE_YAML).expect("parse");
        let serialized = robot.to_yaml().expect("serialize");
        let reparsed = Robot::parse(&serialized).expect("reparse");
        assert_eq!(robot, reparsed);
    }
}
