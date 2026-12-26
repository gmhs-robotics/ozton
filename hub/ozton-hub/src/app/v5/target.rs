//! A serial port alone does not establish a link to a Brain.
use ozton_v5::{ControllerLink, DeviceKind, V5DeviceInfo};

use super::V5Monitor;

impl V5Monitor {
    pub(crate) fn deployment_port(&self) -> Result<&str, &'static str> {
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
) -> Result<&'a str, &'static str> {
    let mut ports = devices.iter().filter(|d| d.kind != DeviceKind::Unknown);
    let Some(device) = ports.next() else {
        return Err("Connect a Brain by USB or use a linked V5 serial controller");
    };
    if ports.next().is_some() {
        return Err("Leave only the intended V5 upload device connected");
    }
    let Some((probed, link, brain_version)) = status else {
        return Err("Refresh the V5 connection to verify the Brain");
    };
    if device != probed || device.system_port.trim().is_empty() {
        return Err("The V5 connection changed. Refresh the device list");
    }
    match (device.kind, link) {
        (DeviceKind::Brain, ControllerLink::DirectBrain) if brain_version => {
            Ok(&device.system_port)
        }
        (DeviceKind::Controller, ControllerLink::Tethered | ControllerLink::Wireless) => {
            Ok(&device.system_port)
        }
        (DeviceKind::Controller, _) => {
            Err("Link the serial controller to a Brain before uploading")
        }
        _ => Err("Check the USB cable and refresh the Brain connection"),
    }
}

#[test]
fn only_verified_unambiguous_v5_links_can_target_a_brain() {
    use ControllerLink::*;
    let brain = V5DeviceInfo {
        kind: DeviceKind::Brain,
        system_port: "COM2".into(),
        user_port: Some("COM3".into()),
    };
    let controller = V5DeviceInfo {
        kind: DeviceKind::Controller,
        system_port: "COM4".into(),
        user_port: None,
    };
    let direct = Some((&brain, DirectBrain, true));
    let usb = std::slice::from_ref(&brain);
    let serial = std::slice::from_ref(&controller);
    assert_eq!(resolve_port(usb, direct), Ok("COM2"));
    assert!(resolve_port(usb, None).is_err());
    assert!(resolve_port(usb, Some((&brain, DirectBrain, false))).is_err());
    assert!(resolve_port(&[], direct).is_err());
    assert!(resolve_port(serial, direct).is_err());
    assert!(resolve_port(&[brain.clone(), controller.clone()], direct).is_err());
    for link in [ControllerOnly, DirectBrain] {
        assert!(resolve_port(serial, Some((&controller, link, false))).is_err());
    }
    for link in [Wireless, Tethered] {
        assert_eq!(
            resolve_port(serial, Some((&controller, link, false))),
            Ok("COM4")
        );
    }
}
