//! Stable component identities are independent of ports, display labels and CAD selections.

use std::{
    collections::{BTreeMap, BTreeSet},
    fmt,
};

use serde::{Deserialize, Deserializer, Serialize, de};

use crate::{
    DescriptionError,
    DescriptionError::Validation,
    Device, DeviceKind, Robot,
    assembly::{CadHardware, DifferentialHardware},
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Accessory {
    pub name: String,
    #[serde(flatten)]
    pub kind: AccessoryKind,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum AccessoryKind {
    Display {},
    PrimaryController {},
    PartnerController {},
    Optical {
        port: u8,
    },
    Vision {
        port: u8,
    },
    AiVision {
        port: u8,
    },
    Electromagnet {
        port: u8,
    },
    Gps {
        port: u8,
        offset_m: [f64; 2],
        position_m: [f64; 2],
        heading_deg: f64,
    },
    Serial {
        port: u8,
        baud: u32,
    },
    RadioLink {
        port: u8,
        link_id: String,
        manager: bool,
    },
    Adi {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        expander: Option<u8>,
        port: u8,
        device: AdiDevice,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum AdiDevice {
    AnalogIn,
    DigitalIn,
    DigitalOut { high: bool },
    Accelerometer { high: bool },
    AddressableLed { length: u8 },
    Encoder { ticks: u32 },
    Gyroscope,
    LightSensor,
    LineTracker,
    Motor { slew: bool },
    Potentiometer { legacy: bool },
    PwmOut,
    RangeFinder,
    Servo,
}

impl AdiDevice {
    pub fn paired(self) -> bool {
        matches!(self, Self::Encoder { .. } | Self::RangeFinder)
    }
}

impl AccessoryKind {
    pub fn smart_port(&self) -> Option<u8> {
        match self {
            Self::Display {} | Self::PrimaryController {} | Self::PartnerController {} => None,
            Self::Adi { expander, .. } => *expander,
            Self::Optical { port }
            | Self::Vision { port }
            | Self::AiVision { port }
            | Self::Electromagnet { port }
            | Self::Gps { port, .. }
            | Self::Serial { port, .. }
            | Self::RadioLink { port, .. } => Some(*port),
        }
    }
}

/// Stable IDs survive renames and port changes.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wiring {
    #[serde(default, deserialize_with = "unique_ids")]
    pub devices: BTreeMap<String, Field>,
    #[serde(default, deserialize_with = "unique_ids")]
    pub accessories: BTreeMap<String, Accessory>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Field {
    pub name: String,
}

#[derive(Debug, PartialEq)]
pub struct Hardware<'a> {
    pub ports: BTreeMap<u8, Claim<'a>>,
    pub drive: Option<String>,
    pub accessories: Vec<&'a Accessory>,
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
    Unassigned,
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
    pub fn expander_ports(&self) -> impl Iterator<Item = u8> + '_ {
        self.accessories
            .values()
            .filter_map(|device| match device.kind {
                AccessoryKind::Adi { expander, .. } => expander,
                _ => None,
            })
    }

    pub fn add_device(&mut self, id: &str, device: &Device) {
        if device.kind == DeviceKind::Radio || self.devices.contains_key(id) {
            return;
        }
        let name = self.available_name(device.label.as_deref().unwrap_or(id));
        self.devices.insert(id.into(), Field { name });
    }

    pub fn available_name(&self, label: &str) -> String {
        let base = suggest_name(label);
        let mut name = base.clone();
        let mut suffix = 2;
        while self.accessories.values().any(|device| device.name == name)
            || self.devices.values().any(|field| field.name == name)
        {
            name = format!("{base}_{suffix}");
            suffix += 1;
        }
        name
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

fn valid_identifier(name: &str) -> bool {
    let mut bytes = name.bytes();
    bytes
        .next()
        .is_some_and(|b| b.is_ascii_alphabetic() || b == b'_')
        && bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_')
        && !matches!(
            name,
            "_" | "as"
                | "break"
                | "const"
                | "continue"
                | "crate"
                | "else"
                | "enum"
                | "extern"
                | "false"
                | "fn"
                | "for"
                | "if"
                | "impl"
                | "in"
                | "let"
                | "loop"
                | "match"
                | "mod"
                | "move"
                | "mut"
                | "pub"
                | "ref"
                | "return"
                | "self"
                | "Self"
                | "static"
                | "struct"
                | "super"
                | "trait"
                | "true"
                | "type"
                | "unsafe"
                | "use"
                | "where"
                | "while"
                | "async"
                | "await"
                | "dyn"
                | "abstract"
                | "become"
                | "box"
                | "do"
                | "final"
                | "macro"
                | "override"
                | "priv"
                | "typeof"
                | "unsized"
                | "virtual"
                | "yield"
                | "try"
                | "gen"
        )
}

fn reserved_identifier(name: &str) -> bool {
    matches!(
        name,
        "peripherals" | "calibration" | "tracking_origin" | "ports" | "footprint"
    )
}

fn check_identifier(name: &str, path: &str) -> Result<(), DescriptionError> {
    if !valid_identifier(name) || reserved_identifier(name) {
        return Err(DescriptionError::Validation(format!(
            "'{path}' must be a valid Rust identifier and not a reserved Hardware field"
        )));
    }
    Ok(())
}

fn suggest_name(label: &str) -> String {
    let mut name = label
        .split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|part| !part.is_empty())
        .collect::<Vec<_>>()
        .join("_")
        .to_ascii_lowercase();
    if name.is_empty() {
        name = "device".into();
    } else if !valid_identifier(&name) || reserved_identifier(&name) {
        name.insert_str(0, "device_");
    }
    name
}

impl Hardware<'_> {
    fn validate_accessories(&self, fields: &mut BTreeSet<String>) -> Result<(), DescriptionError> {
        use AccessoryKind::*;
        let mut smart: BTreeSet<_> = self.ports.keys().copied().collect();
        let mut onboard = std::collections::HashSet::new();
        let mut adi = BTreeSet::new();
        let mut expanders = BTreeSet::new();
        for accessory in &self.accessories {
            let name = &accessory.name;
            check_identifier(name, name)?;
            if !fields.insert(name.clone()) {
                return Err(Validation(format!("duplicate field '{name}'")));
            }
            let error = |message: &str| Validation(format!("device '{name}': {message}"));
            let kind = &accessory.kind;
            if let Some(port) = kind.smart_port() {
                let shared = matches!(kind, Adi { .. }) && !expanders.insert(port);
                if !(1..=21).contains(&port) || (!shared && !smart.insert(port)) {
                    return Err(error(&format!("invalid or occupied Smart Port {port}")));
                }
            }
            match kind {
                Display {} | PrimaryController {} | PartnerController {} => {
                    if !onboard.insert(std::mem::discriminant(kind)) {
                        return Err(error("peripheral already assigned"));
                    }
                }
                Gps {
                    heading_deg,
                    offset_m,
                    position_m,
                    ..
                } if !(0.0..=360.0).contains(heading_deg)
                    || !offset_m
                        .iter()
                        .chain(position_m)
                        .all(|value| value.is_finite()) =>
                {
                    return Err(error("invalid GPS pose"));
                }
                Serial { baud, .. } if *baud == 0 || *baud > i32::MAX as u32 => {
                    return Err(error("invalid baud rate"));
                }
                RadioLink { link_id, .. }
                    if link_id.trim().is_empty() || link_id.contains('\0') =>
                {
                    return Err(error("provide a nonempty radio link ID without NUL"));
                }
                Adi {
                    port,
                    expander,
                    device,
                } => {
                    if !(1..=8).contains(port) || (device.paired() && port.is_multiple_of(2)) {
                        return Err(error("choose A–H or A/C/E/G for a paired device"));
                    }
                    if !adi.insert((*expander, *port))
                        || (device.paired() && !adi.insert((*expander, port + 1)))
                    {
                        return Err(error("three-wire port already assigned"));
                    }
                    match device {
                        AdiDevice::AddressableLed { length } if !(1..=64).contains(length) => {
                            return Err(error("LED length must be 1–64"));
                        }
                        AdiDevice::Encoder { ticks: 0 } => {
                            return Err(error("encoder ticks must be positive"));
                        }
                        _ => {}
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }
}

impl Robot {
    pub fn hardware<'a>(
        &'a self,
        drive: Option<&DifferentialHardware>,
    ) -> Result<Hardware<'a>, DescriptionError> {
        let wiring = self.wiring.as_ref();
        let mut fields = BTreeSet::new();
        if let Some(drive) = drive {
            check_identifier(&drive.name, &drive.name)?;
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
                check_identifier(name, &format!("{path} (port {port})"))?;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Robot, assembly::FirmwareHardware};

    fn valid() -> Robot {
        serde_json::from_str::<Robot>(
            r#"
{
  "name": "Flat",
  "geometry": {
    "left": "1 m",
    "right": "1 m",
    "front": "1 m",
    "rear": "1 m",
    "tracking_origin": [
      0,
      0,
      0
    ]
  },
  "devices": {
    "left": {
      "port": 1,
      "kind": "motor",
      "gearset": "blue"
    },
    "right": {
      "port": 2,
      "kind": "motor",
      "gearset": "exp"
    }
  },
  "wiring": {
    "devices": {
      "left": {"name":"lift_motor"},
      "right": {"name":"pivot_motor"}
    }
  }
}
"#,
        )
        .unwrap()
    }

    #[test]
    fn conflicting_names_and_duplicate_ids_are_rejected() {
        let mut robot = valid();
        let wiring = robot.wiring.as_mut().unwrap();
        wiring.devices.get_mut("left").unwrap().name = "pivot_motor".into();
        let error = robot.validate().unwrap_err().to_string();
        assert!(error.contains("pivot_motor") && error.contains("1 and 2"));
        let mut robot = valid();
        robot.devices.get_mut("right").unwrap().port = 1;
        let error = robot.validate().unwrap_err().to_string();
        for part in ["port 1", "lift_motor", "pivot_motor"] {
            assert!(error.contains(part), "{error}");
        }
        let error =
            serde_json::from_str::<Wiring>(r#"{"devices":{"m":{"name":"x"},"m":{"name":"y"}}}"#)
                .unwrap_err();
        assert!(error.to_string().contains("duplicate hardware ID"));
    }

    #[test]
    fn identifiers_and_owners_are_validated() {
        for name in ["lift.motor", "gen", "peripherals", "ports", ""] {
            let mut robot = valid();
            robot
                .wiring
                .as_mut()
                .unwrap()
                .devices
                .get_mut("left")
                .unwrap()
                .name = name.into();
            assert!(robot.validate().is_err(), "{name}");
        }
        let mut robot = valid();
        robot.devices.remove("left");
        assert!(robot.validate().unwrap_err().to_string().contains("left"));
    }

    #[test]
    fn drive_conflict_does_not_trigger_auto_fallback() {
        let mut doc: serde_json::Value = crate::document::read(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/drivetrain-28002a/robot.ozton"),
        )
        .unwrap();
        let hardware = &mut doc["hardware"];
        let id = hardware["components"]
            .as_object()
            .unwrap()
            .iter()
            .find(|(_, p)| p["smart_port"] == 1)
            .unwrap()
            .0
            .clone();
        hardware["wiring"]["devices"][id] = serde_json::json!({"name":"left_rear"});
        let Err(error) = FirmwareHardware::preview(doc, Default::default()) else {
            panic!("duplicate drive claim")
        };
        let message = error.to_string();
        for part in ["port 1", "drivetrain.model", "left_rear"] {
            assert!(message.contains(part), "{message}");
        }
    }

    #[test]
    fn only_explicit_devices_are_exposed() {
        let mut robot = valid();
        robot.wiring = None;
        assert_eq!(
            robot.hardware(None).unwrap().ports[&1].owner,
            Owner::Unassigned
        );
        let mut wiring = Wiring::default();
        let motor = robot.devices.get_mut("left").unwrap();
        motor.label = Some("Lift motor".into());
        wiring.add_device("left", motor);
        motor.label = Some("Renamed".into());
        motor.port = 11;
        wiring.add_device("left", motor);
        assert_eq!(wiring.devices["left"].name, "lift_motor");
    }

    #[test]
    fn accessories_share_only_the_expander_not_its_ports() {
        use serde_json::json;
        let mut robot = valid();
        let wiring = robot.wiring.as_mut().unwrap();
        wiring.accessories = serde_json::from_value(json!({
            "driver":{"name":"controller","kind":"primary_controller"},
            "switch":{"name":"limit","kind":"adi","port":1,"device":"digital_in"},
            "lift":{"name":"lift","kind":"adi","port":1,"expander":7,"device":{"encoder":{"ticks":360}}},
            "flag":{"name":"flag","kind":"adi","port":3,"expander":7,"device":"servo"}
        })).unwrap();
        robot.validate().unwrap();
        for conflict in [
            json!({"kind":"optical","port":1}),
            json!({"kind":"vision","port":7}),
            json!({"kind":"primary_controller"}),
            json!({"kind":"adi","port":2,"expander":7,"device":"digital_in"}),
            json!({"kind":"adi","port":2,"device":"range_finder"}),
            json!({"kind":"adi","port":5,"device":{"addressable_led":{"length":65}}}),
            json!({"kind":"adi","port":3,"device":{"encoder":{"ticks":0}}}),
            json!({"kind":"adi","port":3,"expander":22,"device":"servo"}),
            json!({"kind":"radio_link","port":11,"manager":true,"link_id":"bad\0id"}),
            json!({"kind":"serial","port":12,"baud":0}),
            json!({"kind":"gps","port":12,"offset_m":[0.,0.],"position_m":[0.,0.],"heading_deg":361.}),
        ] {
            let mut conflict = conflict;
            conflict["name"] = json!("other");
            let accessory = serde_json::from_value(conflict.clone()).unwrap();
            robot
                .wiring
                .as_mut()
                .unwrap()
                .accessories
                .insert("test".into(), accessory);
            assert!(robot.validate().is_err(), "{conflict}");
        }
    }

    #[test]
    fn physical_ports_and_devices_are_independent() {
        use serde_json::json;
        let mut robot = valid();
        robot.wiring = Some(
            serde_json::from_value(json!({"accessories":{
                "drive":{"name":"base","kind":"display"}
            }}))
            .unwrap(),
        );
        assert!(
            robot
                .hardware(None)
                .unwrap()
                .ports
                .values()
                .all(|claim| claim.owner == Owner::Unassigned)
        );
        let wiring = robot.wiring.as_mut().unwrap();
        wiring.devices.insert(
            "right".into(),
            Field {
                name: "base".into(),
            },
        );
        assert!(
            robot
                .validate()
                .unwrap_err()
                .to_string()
                .contains("duplicate field")
        );
        assert!(
            serde_json::from_value::<crate::assembly::DriveSetup>(json!({"mode":"auto"})).is_err()
        );
    }

    #[test]
    fn rejects_grouped_wiring() {
        for old in [
            r#"{"groups":{}}"#,
            r#"{"devices":{"a":{"name":"motor","group":"lift"}}}"#,
            r#"{"accessories":{"b":{"kind":"display","name":"screen","group":"lift"}}}"#,
        ] {
            assert!(serde_json::from_str::<Wiring>(old).is_err(), "{old}");
        }
    }
}
