//! CAD-derived robot geometry, devices, and sensor mounts.

pub mod assembly;
pub mod calibration;
pub mod document;
pub mod units;
pub mod wiring;

pub mod shafts {
    //! Kinematic shaft graph shared by CAD import, simulation and firmware.
    use std::collections::VecDeque;

    /// A plain gear mesh inverts rotation. Reversed mates and chains preserve it.
    pub fn signed_ratio(speed: f64, same_direction: bool) -> Option<f64> {
        (speed.is_finite() && speed.abs() > 1e-9).then_some(if same_direction {
            speed
        } else {
            -speed
        })
    }

    /// A signed ratio and efficiency for each directed edge between joint indices.
    pub struct ShaftGraph(Vec<Vec<(usize, f64, f64)>>);
    #[derive(Clone, Copy)]
    pub struct Member {
        pub index: usize,
        pub ratio: f64,
        pub efficiency: f64,
    }
    impl ShaftGraph {
        pub fn new(count: usize) -> Self {
            Self(vec![vec![]; count])
        }
        pub fn connect(&mut self, a: usize, b: usize, ratio: f64, efficiency: f64) {
            self.0[a].push((b, ratio, efficiency));
            self.0[b].push((a, ratio.recip(), efficiency));
        }
        fn visit(&self, seed: usize, ratios: &mut [Option<f64>]) -> Option<Vec<Member>> {
            let mut queue = VecDeque::from([Member {
                index: seed,
                ratio: 1.,
                efficiency: 1.,
            }]);
            let mut members = Vec::new();
            ratios[seed] = Some(1.);
            while let Some(cur) = queue.pop_front() {
                members.push(cur);
                for &(index, edge, eff) in &self.0[cur.index] {
                    let ratio = cur.ratio * edge;
                    if !ratio.is_finite() || ratio == 0. {
                        return None;
                    }
                    if let Some(old) = ratios[index] {
                        if (old - ratio).abs() > 1e-8 * old.abs().max(ratio.abs()) {
                            return None;
                        }
                    } else {
                        ratios[index] = Some(ratio);
                        queue.push_back(Member {
                            index,
                            ratio,
                            efficiency: cur.efficiency * eff,
                        });
                    }
                }
            }
            Some(members)
        }
        /// Returns None if a cycle implies two different speeds for one shaft.
        pub fn groups(&self) -> Option<Vec<Vec<Member>>> {
            let mut ratios = vec![None; self.0.len()];
            let mut groups = vec![];
            for seed in 0..self.0.len() {
                if ratios[seed].is_none() {
                    groups.push(self.visit(seed, &mut ratios)?);
                }
            }
            Some(groups)
        }
        pub fn relative_to(&self, seed: usize) -> Option<Vec<Member>> {
            self.0.get(seed)?;
            self.visit(seed, &mut vec![None; self.0.len()])
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn signed_ratios_must_agree_around_a_loop() {
            let mut graph = ShaftGraph::new(4);
            graph.connect(0, 1, -2., 0.9);
            graph.connect(1, 2, -3., 1.);
            graph.connect(2, 0, 1. / 6., 1.);
            assert_eq!(graph.groups().unwrap().len(), 2);
            assert_eq!(graph.relative_to(1).unwrap()[1].ratio, -0.5);
            graph.connect(0, 2, -6., 1.);
            assert!(graph.groups().is_none());
            assert!(graph.relative_to(2).is_none());
        }
    }
}

use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
};

use serde::{Deserialize, Serialize};
use thiserror::Error;
pub use units::{Angle, Length, UnitError};

const DEFAULT_SCHEMA_VERSION: u32 = 1;
const fn default_schema_version() -> u32 {
    DEFAULT_SCHEMA_VERSION
}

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
    #[serde(deserialize_with = "wiring::unique_ids")]
    pub devices: BTreeMap<String, Device>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wiring: Option<wiring::Wiring>,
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
            wiring: None,
        }
    }

    pub fn validate(&self) -> Result<(), DescriptionError> {
        if self.schema_version != DEFAULT_SCHEMA_VERSION {
            return Err(DescriptionError::Validation(format!(
                "unsupported schema_version {}; expected {}",
                self.schema_version, DEFAULT_SCHEMA_VERSION
            )));
        }
        self.hardware(None)?;
        Ok(())
    }

    /// Validate physical data independently of generated Rust field names.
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
