//! Stable component identities are independent of ports, display labels and CAD selections.
mod names;
mod resolve;
#[cfg(test)]
mod tests;

use std::{collections::BTreeMap, fmt};

use serde::{Deserialize, Deserializer, Serialize, de};

use crate::{DescriptionError, Device, DeviceKind, assembly::CadHardware};

/// Both maps use stable IDs. The single parent reference is the only ownership edge.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wiring {
    #[serde(default, deserialize_with = "unique_ids")]
    pub groups: BTreeMap<String, Field>,
    #[serde(default, deserialize_with = "unique_ids")]
    pub devices: BTreeMap<String, Field>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Field {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
}

/// Hardware paths are relative to the entrypoint parameter. Type suffixes are
/// relative to its Rust type, so custom entrypoint names work as well.
#[derive(Debug, PartialEq)]
pub struct Hardware<'a> {
    pub groups: BTreeMap<String, String>,
    pub ports: BTreeMap<u8, Claim<'a>>,
    pub grouped: bool,
}

#[derive(Debug, PartialEq)]
pub struct Claim<'a> {
    pub id: &'a str,
    pub name: &'a str,
    pub device: &'a Device,
    pub path: String,
    pub owner: Owner,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Owner {
    Field,
    Model,
    Tracking,
    Radio,
}

impl Hardware<'_> {
    pub fn available(&self) -> impl Iterator<Item = u8> {
        (1..=21).filter(|port| !self.ports.contains_key(port))
    }
}

impl CadHardware {
    /// Keep unwired names in the project for the next reconnect. A missing ID
    /// after reimport cannot be inferred from its old port or display label.
    pub fn wired_fields(&self) -> Result<Option<Wiring>, DescriptionError> {
        let Some(mut wiring) = self.wiring.clone() else {
            return Ok(None);
        };
        for (id, field) in &wiring.devices {
            if !self.components.contains_key(id) {
                return Err(DescriptionError::Validation(format!(
                    "Missing component '{id}' for '{}'. Select the old part, choose Detach for reimport, save and retry. Assign its port to the replacement part.",
                    field.name
                )));
            }
        }
        wiring
            .devices
            .retain(|id, _| self.components[id].smart_port.is_some());
        Ok(Some(wiring))
    }
}

impl Wiring {
    pub fn suggest(&mut self, id: &str, device: &Device) {
        if device.kind == DeviceKind::Radio || self.devices.contains_key(id) {
            return;
        }
        let base = names::suggestion(device.label.as_deref().unwrap_or(id));
        let mut name = base.clone();
        let mut suffix = 2;
        while self
            .groups
            .values()
            .chain(self.devices.values())
            .any(|field| field.name == name)
        {
            name = format!("{base}_{suffix}");
            suffix += 1;
        }
        self.devices.insert(id.into(), Field { name, group: None });
    }

    pub fn remap(&mut self, old: &str, new: &str) {
        if let Some(field) = self.devices.remove(old) {
            self.devices.insert(new.to_owned(), field);
        }
    }
}

// serde's default map visitor silently keeps the last of two owners.
pub(crate) fn unique_ids<'de, D, T>(deserializer: D) -> Result<BTreeMap<String, T>, D::Error>
where
    D: Deserializer<'de>,
    T: Deserialize<'de>,
{
    struct Unique<T>(std::marker::PhantomData<T>);
    impl<'de, T: Deserialize<'de>> de::Visitor<'de> for Unique<T> {
        type Value = BTreeMap<String, T>;
        fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
            f.write_str("a mapping with unique IDs")
        }
        fn visit_map<A: de::MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
            let mut result = BTreeMap::new();
            while let Some(id) = map.next_key::<String>()? {
                if result.contains_key(&id) {
                    return Err(de::Error::custom(format!("duplicate hardware ID '{id}'")));
                }
                result.insert(id, map.next_value()?);
            }
            Ok(result)
        }
    }
    deserializer.deserialize_map(Unique(std::marker::PhantomData))
}
