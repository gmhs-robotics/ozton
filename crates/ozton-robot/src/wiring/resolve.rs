use std::collections::{BTreeMap, BTreeSet};

use super::{Claim, DeviceKind, Hardware, Owner, Wiring, names};
use crate::{
    DescriptionError, DescriptionError::Validation, Robot, assembly::DifferentialHardware,
};

impl Wiring {
    pub fn group_path(&self, id: &str) -> Result<String, DescriptionError> {
        let mut path = Vec::new();
        let mut seen = BTreeSet::new();
        let mut current = Some(id);
        while let Some(key) = current {
            let field = self
                .groups
                .get(key)
                .ok_or_else(|| Validation(format!("missing group '{key}' referenced by '{id}'")))?;
            if key.trim().is_empty() || !seen.insert(key) {
                return Err(Validation(format!(
                    "empty group ID or ownership cycle at '{key}' in {path:?}"
                )));
            }
            names::check(&field.name, &field.name, field.group.is_none(), true)?;
            path.push(field.name.as_str());
            current = field.group.as_deref();
        }
        path.reverse();
        Ok(path.join("."))
    }

    fn resolve_groups(&self) -> Result<BTreeMap<String, String>, DescriptionError> {
        let mut groups = BTreeMap::new();
        let mut types = BTreeMap::new();
        for id in self.groups.keys() {
            let path = self.group_path(id)?;
            let suffix = names::type_suffix(&path);
            if matches!(
                suffix.as_str(),
                "Drive" | "Drivetrain" | "Tracking" | "Peripherals" | ""
            ) {
                return Err(Validation(format!(
                    "group '{path}' collides with reserved Hardware{suffix}"
                )));
            }
            if let Some(previous) = types.insert(suffix.clone(), path.clone()) {
                return Err(Validation(format!(
                    "groups '{previous}' and '{path}' both generate Hardware{suffix}"
                )));
            }
            groups.insert(path, suffix);
        }
        Ok(groups)
    }
}

impl Robot {
    /// Resolve physical ownership after drive detection. Invalid ownership must
    /// never cause Auto to silently fall back to individual ports.
    pub fn hardware<'a>(
        &'a self,
        drive: Option<&DifferentialHardware>,
    ) -> Result<Hardware<'a>, DescriptionError> {
        let grouped = self.wiring.is_some();
        let mut groups = BTreeMap::new();
        if let Some(wiring) = &self.wiring {
            groups = wiring.resolve_groups()?;
            for (id, field) in &wiring.devices {
                if !self.devices.contains_key(id) {
                    return Err(Validation(format!(
                        "missing component '{id}' for '{}'",
                        field.name
                    )));
                }
            }
        }
        let mut paths = BTreeMap::new();
        let mut ports: BTreeMap<u8, Claim<'_>> = BTreeMap::new();
        for (id, device) in &self.devices {
            let port = device.port;
            let field = self.wiring.as_ref().and_then(|w| w.devices.get(id));
            if grouped && field.is_none() && device.kind != DeviceKind::Radio {
                return Err(Validation(format!(
                    "missing Rust name for component '{id}' on port {port}"
                )));
            }
            let name = field.map_or(id.as_str(), |f| f.name.as_str());
            let parent = field.and_then(|f| f.group.as_deref());
            let mut path = match (&self.wiring, parent) {
                (Some(wiring), Some(group)) => format!(
                    "{}.{name}",
                    wiring
                        .group_path(group)
                        .map_err(|e| Validation(format!("{e} for {name} on port {port}")))?
                ),
                _ => name.to_owned(),
            };
            if device.kind != DeviceKind::Radio || field.is_some() || !grouped {
                names::check(
                    name,
                    &format!("{path} (port {port})"),
                    parent.is_none(),
                    grouped,
                )?;
            }
            let owner = if device.kind == DeviceKind::Radio {
                Owner::Radio
            } else if let Some(drive) = drive {
                if drive
                    .left
                    .iter()
                    .chain(&drive.right)
                    .any(|m| m.port == port)
                {
                    Owner::Model
                } else if drive.sensors.iter().any(|s| s.port() == port) {
                    Owner::Tracking
                } else {
                    Owner::Field
                }
            } else {
                Owner::Field
            };
            if owner == Owner::Field {
                if groups.contains_key(&path) {
                    return Err(Validation(format!(
                        "'{path}' on port {port} collides with a group"
                    )));
                }
                if let Some(other) = paths.insert(path.clone(), port) {
                    return Err(Validation(format!(
                        "duplicate field '{path}' on ports {other} and {port}"
                    )));
                }
            } else {
                let target = match owner {
                    Owner::Radio => "ports".to_owned(),
                    Owner::Model | Owner::Tracking => {
                        let prefix = if grouped { "drivetrain." } else { "" };
                        let member = if owner == Owner::Model {
                            "model"
                        } else {
                            "tracking"
                        };
                        format!("{prefix}{member}")
                    }
                    Owner::Field => unreachable!(),
                };
                if parent.is_some() {
                    return Err(Validation(format!(
                        "port {port} claimed by both '{path}' and '{target}'"
                    )));
                }
                path = target;
            }
            if let Some(other) = ports.get(&port) {
                return Err(Validation(format!(
                    "duplicate port {port} on '{}' and '{path}'",
                    other.path
                )));
            }
            ports.insert(
                port,
                Claim {
                    id,
                    name,
                    device,
                    path,
                    owner,
                },
            );
        }
        self.validate_model()?;
        Ok(Hardware {
            groups,
            ports,
            grouped,
        })
    }
}
