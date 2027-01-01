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
            names::check(&field.name, &field.name, field.group.is_none())?;
            path.push(field.name.as_str());
            current = field.group.as_deref();
        }
        path.reverse();
        Ok(path.join("."))
    }

    fn field_path(&self, name: &str, group: Option<&str>) -> Result<String, DescriptionError> {
        match group {
            Some(id) => Ok(format!("{}.{name}", self.group_path(id)?)),
            None => Ok(name.to_owned()),
        }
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
    pub fn hardware<'a>(
        &'a self,
        drive: Option<&DifferentialHardware>,
    ) -> Result<Hardware<'a>, DescriptionError> {
        let wiring = self.wiring.as_ref();
        let groups = wiring
            .map(Wiring::resolve_groups)
            .transpose()?
            .unwrap_or_default();
        let mut fields: BTreeSet<_> = groups.keys().cloned().collect();
        if let Some(drive) = drive {
            names::check(&drive.name, &drive.name, true)?;
            if !fields.insert(drive.name.clone()) {
                return Err(Validation(format!("duplicate field '{}'", drive.name)));
            }
        }
        if let Some(wiring) = wiring {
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
            let name = field.map_or(id.as_str(), |f| f.name.as_str());
            let parent = field.and_then(|f| f.group.as_deref());
            let mut path = match wiring {
                Some(wiring) => wiring
                    .field_path(name, parent)
                    .map_err(|error| Validation(format!("{error} for {name} on port {port}")))?,
                None => name.to_owned(),
            };
            if field.is_some() {
                names::check(name, &format!("{path} (port {port})"), parent.is_none())?;
            }
            let owner = if device.kind == DeviceKind::Radio {
                Owner::Radio
            } else if drive.is_some_and(|d| d.left.iter().chain(&d.right).any(|m| m.port == port)) {
                Owner::Model
            } else if drive.is_some_and(|d| d.sensors.iter().any(|s| s.port() == port)) {
                Owner::Tracking
            } else if field.is_some() {
                Owner::Field
            } else {
                Owner::Unassigned
            };
            if owner == Owner::Field {
                if let Some(other) = paths.insert(path.clone(), port) {
                    return Err(Validation(format!(
                        "duplicate field '{path}' on ports {other} and {port}"
                    )));
                }
                if !fields.insert(path.clone()) {
                    return Err(Validation(format!(
                        "'{path}' on port {port} collides with a group or drivetrain"
                    )));
                }
            } else {
                let target = match (owner, drive) {
                    (Owner::Radio, _) => "radio diagnostics".to_owned(),
                    (Owner::Model, Some(drive)) => format!("{}.model", drive.name),
                    (Owner::Tracking, Some(drive)) => format!("{}.tracking", drive.name),
                    _ => String::new(),
                };
                if field.is_some() {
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
        let hardware = Hardware {
            groups,
            ports,
            drive: drive.map(|drive| drive.name.clone()),
            accessories: wiring
                .into_iter()
                .flat_map(|wiring| {
                    wiring.accessories.values().map(|accessory| {
                        let path =
                            wiring.field_path(&accessory.name, accessory.group.as_deref())?;
                        Ok((path, accessory))
                    })
                })
                .collect::<Result<_, DescriptionError>>()?,
        };
        hardware.validate_accessories(&mut fields)?;
        Ok(hardware)
    }
}
