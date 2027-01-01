use ozton_robot::{
    wiring::{Hardware, Owner},
    DescriptionError, DeviceKind,
};

use crate::Form;

pub(super) fn show(ui: &mut Form, result: Result<Hardware<'_>, DescriptionError>) {
    let hardware = match result {
        Ok(hw) => hw,
        Err(error) => {
            ui.colored_label(ui.p.red, error.to_string());
            return;
        }
    };
    ui.section("Generated fields", true, |ui| {
        for (path, accessory) in hardware.accessories {
            ui.monospace(format!("hw.{path}"));
            ui.weak(super::accessories::title(&accessory.kind));
        }
        for (path, suffix) in &hardware.groups {
            ui.monospace(format!("hw.{path}"));
            ui.weak(format!("Hardware{suffix}"));
        }
        if let Some(prefix) = hardware.drive {
            for (owner, name, ty) in [
                (Owner::Model, "model", "Differential<Footprint>"),
                (Owner::Tracking, "tracking", "HardwareTracking"),
            ] {
                ui.monospace(format!("hw.{prefix}.{name}"));
                ui.weak(ty);
                let ports = hardware
                    .ports
                    .values()
                    .filter(|c| c.owner == owner)
                    .map(|c| format!("P{} · {}", c.device.port, kind(c.device.kind)))
                    .collect::<Vec<_>>();
                if !ports.is_empty() {
                    ui.weak(ports.join(", "));
                }
            }
            ui.monospace(format!("hw.{prefix}.velocity"));
            ui.weak("VelocityConfig");
        }
        for (port, claim) in &hardware.ports {
            if claim.owner == Owner::Radio {
                ui.weak(format!("P{port} · Radio · diagnostics only"));
            } else if claim.owner == Owner::Field {
                ui.monospace(format!("hw.{}", claim.path));
                let ty = kind(claim.device.kind);
                if claim.device.mount.is_some() && claim.device.kind != DeviceKind::Motor {
                    ui.weak(format!("P{port} · Mounted<{ty}>"));
                } else {
                    ui.weak(format!("P{port} · {ty}"));
                }
            }
        }
    });
}

fn kind(device: DeviceKind) -> &'static str {
    match device {
        DeviceKind::Motor => "Motor",
        DeviceKind::Inertial => "InertialSensor",
        DeviceKind::Distance => "DistanceSensor",
        DeviceKind::Rotation => "RotationSensor",
        DeviceKind::Radio => "Radio",
    }
}
