use std::time::Duration;

use serde::{Deserialize, Serialize};
use vex_v5_serial::serial::{SerialConnection, SerialDevice, find_devices};

use crate::error::{V5Error, V5Result};

/// Kind of V5 hardware discovered on USB.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeviceKind {
    Brain,
    Controller,
    Unknown,
}

/// Non-interactive description of a discovered VEX V5 serial device.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct V5DeviceInfo {
    pub kind: DeviceKind,
    pub system_port: String,
    pub user_port: Option<String>,
}

impl V5DeviceInfo {
    /// Human-readable display label for UI pickers and logs.
    pub fn label(&self) -> String {
        match self.kind {
            DeviceKind::Brain => format!("V5 Brain ({})", self.system_port),
            DeviceKind::Controller => format!("V5 Controller ({})", self.system_port),
            DeviceKind::Unknown => format!("V5 Device ({})", self.system_port),
        }
    }
}

/// Discovers all connected VEX V5 brains and controllers without prompting.
pub fn list_devices() -> V5Result<Vec<V5DeviceInfo>> {
    let devices = find_devices()?;
    Ok(devices
        .into_iter()
        .map(|dev| match dev {
            SerialDevice::Brain {
                system_port,
                user_port,
            } => V5DeviceInfo {
                kind: DeviceKind::Brain,
                system_port,
                user_port: Some(user_port),
            },
            SerialDevice::Controller { system_port } => V5DeviceInfo {
                kind: DeviceKind::Controller,
                system_port,
                user_port: None,
            },
            SerialDevice::Unknown { system_port } => V5DeviceInfo {
                kind: DeviceKind::Unknown,
                system_port,
                user_port: None,
            },
        })
        .collect())
}

/// Opens a [`SerialConnection`] to an explicit port or auto-selects Brain before Controller.
pub fn open_device(preferred_port: Option<&str>) -> V5Result<(SerialConnection, V5DeviceInfo)> {
    let devices = find_devices()?;
    let chosen = if let Some(port) = preferred_port.filter(|p| !p.trim().is_empty()) {
        devices
            .into_iter()
            .find(|dev| dev.system_port() == port || dev.user_port().as_deref() == Some(port))
            .ok_or_else(|| V5Error::PortNotFound(port.to_owned()))?
    } else {
        select_best_device(devices)?
    };

    let info = match &chosen {
        SerialDevice::Brain {
            system_port,
            user_port,
        } => V5DeviceInfo {
            kind: DeviceKind::Brain,
            system_port: system_port.clone(),
            user_port: Some(user_port.clone()),
        },
        SerialDevice::Controller { system_port } => V5DeviceInfo {
            kind: DeviceKind::Controller,
            system_port: system_port.clone(),
            user_port: None,
        },
        SerialDevice::Unknown { .. } => return Err(V5Error::UnsupportedDevice),
    };

    let conn = chosen.connect(Duration::from_secs(5))?;
    Ok((conn, info))
}

fn select_best_device(devices: Vec<SerialDevice>) -> V5Result<SerialDevice> {
    if let Some(brain) = devices
        .iter()
        .find(|d| matches!(d, SerialDevice::Brain { .. }))
        .cloned()
    {
        return Ok(brain);
    }
    if let Some(controller) = devices
        .iter()
        .find(|d| matches!(d, SerialDevice::Controller { .. }))
        .cloned()
    {
        return Ok(controller);
    }
    if devices.is_empty() {
        Err(V5Error::NoDeviceFound)
    } else {
        Err(V5Error::UnsupportedDevice)
    }
}
