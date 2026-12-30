use ozton_robot::{
    wiring::{Hardware, Owner},
    DescriptionError, DeviceKind,
};

use crate::Form;

pub(super) fn show(
    ui: &mut Form,
    result: Result<Hardware<'_>, DescriptionError>,
    cad: bool,
    legacy: bool,
) {
    let hardware = match result {
        Ok(hw) => hw,
        Err(error) => {
            ui.colored_label(ui.p.red, error.to_string());
            return;
        }
    };
    let migrating = legacy && hardware.grouped;
    let title = if migrating {
        "Migration preview"
    } else {
        "Generated fields"
    };
    ui.section(title, true, |ui| {
        let field = |ui: &mut Form, old: &str, path: &str| {
            if migrating && old != path {
                ui.weak(format!("hw.{old} →"));
            }
            ui.monospace(format!("hw.{path}"));
        };
        for (path, suffix) in &hardware.groups {
            ui.monospace(format!("hw.{path}"));
            ui.weak(format!("Hardware{suffix}"));
        }
        if hardware.ports.values().any(|c| c.owner == Owner::Model) {
            let prefix = if hardware.grouped { "drivetrain." } else { "" };
            for (owner, name, ty) in [
                (Owner::Model, "model", "Differential<Footprint>"),
                (Owner::Tracking, "tracking", "HardwareTracking"),
            ] {
                field(ui, name, &format!("{prefix}{name}"));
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
            field(ui, "velocity", &format!("{prefix}velocity"));
            ui.weak("VelocityConfig");
        }
        for (port, claim) in &hardware.ports {
            if claim.owner == Owner::Radio {
                ui.weak(format!("P{port} · Radio · diagnostics only"));
            } else if claim.owner == Owner::Field {
                let old = if cad {
                    format!("port_{port}")
                } else {
                    claim.id.to_owned()
                };
                field(ui, &old, &claim.path);
                let ty = kind(claim.device.kind);
                if claim.device.mount.is_some() {
                    ui.weak(format!("P{port} · Mounted<{ty}>"));
                } else {
                    ui.weak(format!("P{port} · {ty}"));
                }
            }
        }
        if hardware.grouped {
            ui.collapsing("hw.peripherals", |ui| {
                ui.monospace("adi_a … adi_h");
                for p in hardware.available() {
                    ui.monospace(format!("port_{p}"));
                }
            });
        } else {
            let ports = hardware
                .available()
                .map(|p| p.to_string())
                .collect::<Vec<_>>();
            if !ports.is_empty() {
                ui.weak(format!("Unused Smart Ports · {}", ports.join(", ")));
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
