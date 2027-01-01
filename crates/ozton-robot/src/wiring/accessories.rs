use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use super::{Hardware, names};
use crate::{DescriptionError, DescriptionError::Validation};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Accessory {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
    #[serde(flatten)]
    pub kind: AccessoryKind,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum AccessoryKind {
    Display,
    PrimaryController,
    PartnerController,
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
            Self::Display | Self::PrimaryController | Self::PartnerController => None,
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

impl Hardware<'_> {
    pub(super) fn validate_accessories(
        &self,
        fields: &mut BTreeSet<String>,
    ) -> Result<(), DescriptionError> {
        use AccessoryKind::*;
        let mut smart: BTreeSet<_> = self.ports.keys().copied().collect();
        let mut onboard = std::collections::HashSet::new();
        let mut adi = BTreeSet::new();
        let mut expanders = BTreeSet::new();
        for (name, accessory) in &self.accessories {
            names::check(&accessory.name, name, accessory.group.is_none())?;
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
                Display | PrimaryController | PartnerController => {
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
