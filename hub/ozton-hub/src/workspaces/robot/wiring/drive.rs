use ozton_robot::{
    assembly::{CadHardware, DriveSetup},
    calibration::Calibration,
    DeviceKind,
};

use super::{controls, Draft};
use crate::{
    workspaces::robot::sim_config::{drivetrain::Preview, origins},
    Form,
};

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(super) enum Step {
    Left,
    Right,
    Tracking,
    Settings,
}

impl Step {
    pub(super) fn next(self) -> Option<Self> {
        match self {
            Self::Left => Some(Self::Right),
            Self::Right => Some(Self::Tracking),
            Self::Tracking => Some(Self::Settings),
            Self::Settings => None,
        }
    }
    pub(super) fn previous(self) -> Option<Self> {
        match self {
            Self::Left => None,
            Self::Right => Some(Self::Left),
            Self::Tracking => Some(Self::Right),
            Self::Settings => Some(Self::Tracking),
        }
    }

    fn members(self, setup: &mut DriveSetup) -> Option<&mut Vec<String>> {
        match self {
            Self::Left => Some(&mut setup.left),
            Self::Right => Some(&mut setup.right),
            Self::Tracking => Some(&mut setup.tracking),
            Self::Settings => None,
        }
    }
}

pub(super) fn available(hardware: &CadHardware, step: Step, port: u8) -> Option<&String> {
    let drive = hardware.drivetrain.as_ref()?;
    hardware.components.iter().find_map(|(id, part)| {
        if part.smart_port != Some(port)
            || hardware
                .wiring
                .as_ref()
                .is_some_and(|w| w.devices.contains_key(id))
        {
            return None;
        }
        let selectable = match step {
            Step::Left => part.kind == DeviceKind::Motor && !drive.right.contains(id),
            Step::Right => part.kind == DeviceKind::Motor && !drive.left.contains(id),
            Step::Tracking => {
                part.mount.is_some()
                    && matches!(
                        part.kind,
                        DeviceKind::Distance | DeviceKind::Rotation | DeviceKind::Inertial
                    )
            }
            Step::Settings => false,
        };
        selectable.then_some(id)
    })
}

fn select_ports(ui: &mut Form, hardware: &mut CadHardware, step: Step) -> bool {
    let Some(setup) = hardware.drivetrain.as_ref() else {
        return false;
    };
    ui.heading(match step {
        Step::Left => "Select left motor ports",
        Step::Right => "Select right motor ports",
        Step::Tracking => "Select tracking ports",
        Step::Settings => return false,
    });
    let picked = controls::ports(ui, false, |port| {
        let id = available(hardware, step, port);
        (
            id.is_some(),
            id.is_some_and(|id| setup.members().any(|member| member == id)),
        )
    });
    if step == Step::Tracking {
        ui.weak("Optional. Drive encoders are included. Choose mounted tracking sensors.");
    } else {
        ui.weak("Choose one or more wired motors. Select a highlighted port again to release it.");
    }
    if !(1..=21).any(|port| available(hardware, step, port).is_some()) {
        ui.weak(
            "No ports available. Check Physical wiring and release any standalone devices first.",
        );
    }
    let selection = picked
        .and_then(|port| available(hardware, step, port))
        .cloned();
    let Some(members) = hardware.drivetrain.as_mut().and_then(|d| step.members(d)) else {
        return false;
    };
    let mut toggle = selection;
    for id in members.iter() {
        let part = hardware.components.get(id);
        let label = part.and_then(|p| p.label.as_deref()).unwrap_or(id);
        if let Some(port) = part.and_then(|p| p.smart_port) {
            ui.readout(&format!("Port {port}"), label);
        } else if ui.button(format!("Unassign {label}")) {
            toggle = Some(id.clone());
        }
    }
    if let Some(id) = toggle {
        if members.contains(&id) {
            members.retain(|m| m != &id);
        } else {
            members.push(id);
        }
        return true;
    }
    false
}

impl Draft {
    pub(super) fn drivetrain(&mut self, ui: &mut Form, profile: Option<&Calibration>) {
        let Some(setup) = self.bundle.hardware.drivetrain.as_mut() else {
            return;
        };
        ui.heading("Drivetrain");
        ui.segmented(|ui| {
            ui.seg(&mut self.step, Step::Left, "Left");
            ui.seg(&mut self.step, Step::Right, "Right");
            ui.seg(&mut self.step, Step::Tracking, "Tracking");
            ui.seg(&mut self.step, Step::Settings, "Settings");
        });
        let changed = if self.step == Step::Settings {
            let mut changed = ui.text(&mut setup.name, "Rust identifier");
            changed |= ui.toggle(&mut setup.motor_balance, "Balance motor output");
            Preview::show(&mut self.drive, ui, &self.bundle, self.changes, profile);
            let wheels = self.drive.as_ref().and_then(|d| d.wheels(self.changes));
            ui.collapsing("Wheels and origin", |ui| {
                changed |= origins::show(ui, &mut self.bundle, ui.p, wheels);
            });
            changed
        } else {
            ui.scope(self.step, |ui| {
                select_ports(ui, &mut self.bundle.hardware, self.step)
            })
        };
        if changed {
            self.changes += 1;
            self.error = None;
        }
    }
}
