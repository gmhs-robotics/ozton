use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::{Device, DeviceKind, Robot};
use ozton_sim_core::{SimRobotSpec, spec::OnshapeAssemblyId};

use crate::{
    ImportError,
    mechanisms::sanitize_ident,
    traversal::Part,
    vex_catalog::{Component, Sensor as VexSensor},
};

pub(crate) struct DevicePorts<'a> {
    robot: Option<&'a Robot>,
    saved: BTreeMap<&'a [String], &'a str>,
    reviewed: BTreeSet<&'a [String]>,
    reserved_devices: BTreeSet<&'a str>,
    free_ports: BTreeSet<u8>,
    pub occurrences: BTreeMap<String, Vec<String>>,
    pub warnings: Vec<String>,
}

impl<'a> DevicePorts<'a> {
    pub fn new(
        parts: &[Part],
        robot: Option<&'a Robot>,
        assembly: Option<&OnshapeAssemblyId>,
        previous: Option<&'a SimRobotSpec>,
    ) -> Self {
        let mut free_ports: BTreeSet<_> = (1..=21).collect();
        if let Some(robot) = robot {
            for device in robot.devices.values() {
                free_ports.remove(&device.port);
            }
        }
        let mut ports = Self {
            robot,
            saved: BTreeMap::new(),
            reviewed: BTreeSet::new(),
            reserved_devices: BTreeSet::new(),
            free_ports,
            occurrences: BTreeMap::new(),
            warnings: Vec::new(),
        };
        let Some(previous) = previous else {
            return ports;
        };
        let Some(cad) = previous
            .cad
            .as_ref()
            .filter(|cad| assembly.is_some() && cad.onshape_assembly.as_ref() == assembly)
        else {
            if !previous.device_bindings.is_empty() {
                ports.warnings.push(
                    "Imported assembly identity differs or is unavailable. Review all CAD device bindings."
                        .into(),
                );
            }
            return ports;
        };

        let current: BTreeMap<_, _> = parts
            .iter()
            .filter_map(|part| Some((part.path.as_slice(), device_kind(part)?)))
            .collect();
        let previous_kinds: BTreeMap<_, _> = previous
            .motors
            .iter()
            .map(|motor| (motor.id.as_str(), DeviceKind::Motor))
            .chain(
                previous
                    .sensors
                    .iter()
                    .filter_map(|sensor| Some((sensor.id.as_str(), sensor.project_device_kind()?))),
            )
            .collect();
        for (id, path) in &cad.component_occurrences {
            let current_kind = current.get(path.as_slice());
            if current_kind.is_some() && current_kind == previous_kinds.get(id.as_str()) {
                ports.reviewed.insert(path);
            }
        }

        for (id, name) in &previous.device_bindings {
            let unique_device = ports.reserved_devices.insert(name.as_str());
            let path = cad.component_occurrences.get(id).filter(|path| {
                unique_device
                    && ports.reviewed.contains(path.as_slice())
                    && robot
                        .and_then(|robot| robot.devices.get(name))
                        .is_some_and(|device| Some(&device.kind) == current.get(path.as_slice()))
            });
            if let Some(path) = path {
                ports.saved.insert(path, name);
            } else {
                ports.warnings.push(format!(
                    "Review the binding for '{name}'. Its saved CAD component '{id}' or compatible project device could not be matched."
                ));
            }
        }
        ports
    }

    pub fn assign(
        &mut self,
        part: &Part,
        id: &str,
        bindings: &mut BTreeMap<String, String>,
    ) -> Result<u8, ImportError> {
        if let Some(kind) = device_kind(part) {
            self.occurrences.insert(id.to_owned(), part.path.clone());
            if let Some(name) = self.saved.get(part.path.as_slice())
                && let Some(device) = self.robot.and_then(|robot| robot.devices.get(*name))
            {
                bindings.insert(id.to_owned(), (*name).to_owned());
                return Ok(device.port);
            }
            if !self.reviewed.contains(part.path.as_slice())
                && let Some((name, device)) = match_robot_yaml_device(self.robot, kind, &part.name)
                && self.reserved_devices.insert(name)
            {
                bindings.insert(id.to_owned(), name.to_owned());
                return Ok(device.port);
            }
        }
        self.free_ports.pop_first().ok_or_else(|| {
            ImportError::Invalid(format!(
                "No free V5 smart port for CAD component '{}'",
                part.name
            ))
        })
    }
}

fn device_kind(part: &Part) -> Option<DeviceKind> {
    match part.component {
        Component::Motor(_) => Some(DeviceKind::Motor),
        Component::Sensor(VexSensor::Imu) => Some(DeviceKind::Inertial),
        Component::Sensor(VexSensor::Distance) => Some(DeviceKind::Distance),
        Component::Sensor(VexSensor::Rotation) => Some(DeviceKind::Rotation),
        Component::Sensor(VexSensor::Radio) => Some(DeviceKind::Radio),
        _ => None,
    }
}

fn match_robot_yaml_device<'a>(
    robot: Option<&'a Robot>,
    kind: DeviceKind,
    part_name: &str,
) -> Option<(&'a str, &'a Device)> {
    let robot = robot?;
    let part = format!("_{}_", sanitize_ident(part_name));
    let mut best = None;
    let mut best_score = 0;
    for (name, device) in robot
        .devices
        .iter()
        .filter(|(_, device)| device.kind == kind)
    {
        let label = sanitize_ident(name);
        let matches_full_name = part.contains(&format!("_{label}_"));
        let matches_sensor_name = kind != DeviceKind::Motor
            && label
                .split('_')
                .filter(|word| {
                    word.len() >= 3 && !matches!(*word, "range" | "sensor" | "rot" | "enc")
                })
                .any(|word| part.split('_').any(|component| word == component));
        let score = if matches_full_name {
            3
        } else if matches_sensor_name {
            2
        } else if matches!(kind, DeviceKind::Inertial | DeviceKind::Radio) {
            1
        } else {
            continue;
        };
        match score.cmp(&best_score) {
            std::cmp::Ordering::Greater => {
                best = Some((name.as_str(), device));
                best_score = score;
            }
            std::cmp::Ordering::Equal => best = None,
            std::cmp::Ordering::Less => {}
        }
    }
    best
}
