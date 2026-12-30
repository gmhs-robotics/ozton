//! A serial port alone does not establish a link to a Brain.
use ozton_v5::{ControllerLink, DeviceKind, V5DeviceInfo};

use super::V5Monitor;

impl V5Monitor {
    pub(crate) fn deployment_port(&self) -> Result<&str, super::Blocked> {
        if self.paused_for_io {
            return Err("V5 serial port is busy".into());
        }
        if self.refreshing() {
            return Err("Verifying the Brain connection".into());
        }
        let status = self.snapshot.as_ref().map(|s| {
            (
                &s.device,
                s.link,
                s.vexos_version.is_some() || s.cpu0_version.is_some(),
            )
        });
        resolve_port(&self.devices, status)
    }
}

fn resolve_port<'a>(
    devices: &'a [V5DeviceInfo],
    status: Option<(&V5DeviceInfo, ControllerLink, bool)>,
) -> Result<&'a str, super::Blocked> {
    let mut ports = devices.iter().filter(|d| d.kind != DeviceKind::Unknown);
    let Some(device) = ports.next() else {
        return Err("Connect a Brain by USB or use a linked V5 serial controller".into());
    };
    if ports.next().is_some() {
        return Err("Leave only the intended V5 upload device connected".into());
    }
    let Some((probed, link, brain_version)) = status else {
        return Err("Refresh the V5 connection to verify the Brain".into());
    };
    if device != probed || device.system_port.trim().is_empty() {
        return Err("The V5 connection changed. Refresh the device list".into());
    }
    match (device.kind, link) {
        (DeviceKind::Brain, ControllerLink::DirectBrain) if brain_version => {
            Ok(&device.system_port)
        }
        (DeviceKind::Controller, ControllerLink::Tethered | ControllerLink::Wireless) => {
            Ok(&device.system_port)
        }
        (DeviceKind::Controller, _) => {
            Err("Link the serial controller to a Brain before uploading".into())
        }
        _ => Err("Check the USB cable and refresh the Brain connection".into()),
    }
}

#[test]
fn discovery_requires_a_matching_probe() {
    let brain = V5DeviceInfo {
        kind: DeviceKind::Brain,
        system_port: "brain".into(),
        user_port: None,
    };
    let controller = V5DeviceInfo {
        kind: DeviceKind::Controller,
        system_port: "controller".into(),
        user_port: None,
    };
    let usb = std::slice::from_ref(&brain);
    assert!(resolve_port(usb, None).is_err());
    assert!(resolve_port(usb, Some((&brain, ControllerLink::DirectBrain, false))).is_err());
    assert_eq!(
        resolve_port(usb, Some((&brain, ControllerLink::DirectBrain, true))).unwrap(),
        "brain"
    );
    let linked = Some((&controller, ControllerLink::Wireless, false));
    assert!(resolve_port(usb, linked).is_err());
    assert!(resolve_port(&[brain.clone(), controller.clone()], linked).is_err());
    assert_eq!(
        resolve_port(std::slice::from_ref(&controller), linked).unwrap(),
        "controller"
    );
}
