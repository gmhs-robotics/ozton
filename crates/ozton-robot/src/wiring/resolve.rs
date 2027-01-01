use std::collections::{BTreeMap, BTreeSet};

use super::{Claim, DeviceKind, Hardware, Owner, names};
use crate::{
    DescriptionError, DescriptionError::Validation, Robot, assembly::DifferentialHardware,
};

impl Robot {
    pub fn hardware<'a>(
        &'a self,
        drive: Option<&DifferentialHardware>,
    ) -> Result<Hardware<'a>, DescriptionError> {
        let wiring = self.wiring.as_ref();
        let mut fields = BTreeSet::new();
        if let Some(drive) = drive {
            names::check(&drive.name, &drive.name)?;
            fields.insert(drive.name.clone());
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
            let mut path = name.to_owned();
            if field.is_some() {
                names::check(name, &format!("{path} (port {port})"))?;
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
                        "'{path}' on port {port} collides with the drivetrain"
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
            ports,
            drive: drive.map(|drive| drive.name.clone()),
            accessories: wiring
                .into_iter()
                .flat_map(|wiring| wiring.accessories.values())
                .collect(),
        };
        hardware.validate_accessories(&mut fields)?;
        Ok(hardware)
    }
}
