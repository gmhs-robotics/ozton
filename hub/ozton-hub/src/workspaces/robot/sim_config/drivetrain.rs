//! Resolve the current editor revision, including unsaved wheel and wiring edits.
use ozton_robot::{
    assembly::{DifferentialHardware, DriveMotor, DriveSetup, TrackingSensor},
    calibration::Calibration,
    DeviceKind,
};
use ozton_robot_model::RobotCadBundle;

use crate::Form;

pub(super) struct Preview {
    revision: u64,
    calibration: Option<Calibration>,
    drive: Result<DifferentialHardware, String>,
}

impl Preview {
    pub fn show(
        cache: &mut Option<Self>,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        revision: u64,
        profile: Option<&Calibration>,
    ) -> bool {
        if let Some(cached) = cache
            .as_ref()
            .filter(|c| c.revision == revision && c.calibration.as_ref() == profile)
        {
            return cached.edit(ui, bundle);
        }
        let preview = Self {
            revision,
            calibration: profile.cloned(),
            drive: bundle
                .differential_hardware(profile.cloned().unwrap_or_default())
                .map_err(|e| e.to_string()),
        };
        cache.insert(preview).edit(ui, bundle)
    }

    pub(super) fn wheels(&self, revision: u64) -> Option<&std::collections::BTreeSet<Vec<String>>> {
        if revision != self.revision {
            return None;
        }
        Some(&self.drive.as_ref().ok()?.drive_wheels)
    }

    fn details(&self, ui: &mut Form, drive: &DifferentialHardware) {
        ui.readout("Left motors", ports(&drive.left));
        ui.readout("Right motors", ports(&drive.right));
        let profile = self.calibration.as_ref();
        let width = if profile.is_some_and(|p| p.track_width_m.is_some()) {
            "Measured track"
        } else {
            "Track width"
        };
        let diameter = if profile.is_some_and(|p| p.drive_diameter_m.is_some()) {
            "Measured wheel"
        } else {
            "Wheel diameter"
        };
        ui.readout(width, format!("{:.3} mm", drive.track_width_m * 1000.));
        ui.readout(
            diameter,
            format!("{:.2} in", drive.wheel_diameter_m / 0.0254),
        );
        ui.collapsing("Wheel turns per motor turn", |ui| {
            for m in drive.left.iter().chain(&drive.right) {
                ui.readout(
                    &format!("Port {}", m.port),
                    format!("{:.4}", m.wheel_turns_per_motor_turn),
                );
            }
        });
    }

    fn edit(&self, ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
        let Some(setup) = &mut bundle.hardware.drivetrain else {
            if ui.primary("Add drivetrain") {
                bundle.hardware.drivetrain = Some(DriveSetup {
                    name: "drivetrain".into(),
                    left: Vec::new(),
                    right: Vec::new(),
                    tracking: Vec::new(),
                    motor_balance: true,
                });
                return true;
            }
            ui.weak(
                "Assign ports in Wiring, then add a differential drivetrain and select its wheels.",
            );
            return false;
        };
        let mut changed = ui.text(&mut setup.name, "Rust identifier");
        changed |= ui.toggle(&mut setup.motor_balance, "Balance motor output");
        if ui.destructive("Remove drivetrain") {
            bundle.hardware.drivetrain = None;
            return true;
        }
        ui.card_section("Drive motors", true, |ui| {
            ui.weak("Remove standalone devices in Wiring before assigning them here.");
            for (id, part) in &bundle.hardware.components {
                let Some(port) = part.smart_port else {
                    continue;
                };
                if part.kind != DeviceKind::Motor
                    || bundle
                        .hardware
                        .wiring
                        .as_ref()
                        .is_some_and(|w| w.devices.contains_key(id))
                {
                    continue;
                }
                ui.scope(id, |ui| {
                    ui.label(format!("P{port} · {}", part.label.as_deref().unwrap_or(id)));
                    let previous = if setup.left.contains(id) {
                        Some("Left")
                    } else if setup.right.contains(id) {
                        Some("Right")
                    } else {
                        None
                    };
                    let mut side = previous;
                    ui.segmented(|ui| {
                        ui.seg(&mut side, None, "Unused");
                        ui.seg(&mut side, Some("Left"), "Left");
                        ui.seg(&mut side, Some("Right"), "Right");
                    });
                    if side != previous {
                        setup.left.retain(|key| key != id);
                        setup.right.retain(|key| key != id);
                        match side {
                            Some("Left") => setup.left.push(id.clone()),
                            Some("Right") => setup.right.push(id.clone()),
                            _ => {}
                        }
                        changed = true;
                    }
                });
            }
        });
        ui.card_section("Tracking sources", true, |ui| {
            ui.weak("Drive encoders are included. Select mounted sensors for tracking.");
            for (id, part) in &bundle.hardware.components {
                let Some(port) = part.smart_port else {
                    continue;
                };
                if part.mount.is_none()
                    || !matches!(
                        part.kind,
                        DeviceKind::Distance | DeviceKind::Rotation | DeviceKind::Inertial
                    )
                    || bundle
                        .hardware
                        .wiring
                        .as_ref()
                        .is_some_and(|w| w.devices.contains_key(id))
                {
                    continue;
                }
                let mut selected = setup.tracking.contains(id);
                let label = part.label.as_deref().unwrap_or(id);
                if ui.toggle(&mut selected, format!("P{port} · {label}")) {
                    if selected {
                        setup.tracking.push(id.clone());
                    } else {
                        setup.tracking.retain(|key| key != id);
                    }
                    changed = true;
                }
                if let Some(TrackingSensor::Wheel { diameter_m, .. }) = self
                    .drive
                    .as_ref()
                    .ok()
                    .and_then(|d| d.sensors.iter().find(|s| s.port() == port))
                {
                    ui.readout(
                        "Effective diameter",
                        format!("{:.2} in", diameter_m / 0.0254),
                    );
                }
            }
        });
        let unavailable: Vec<_> = setup
            .members()
            .filter(|id| {
                !bundle.hardware.components.get(*id).is_some_and(|part| {
                    part.smart_port.is_some()
                        && (part.kind == DeviceKind::Motor || part.mount.is_some())
                })
            })
            .cloned()
            .collect();
        for id in unavailable {
            if ui.button(format!("Unassign {id}")) {
                setup.left.retain(|key| key != &id);
                setup.right.retain(|key| key != &id);
                setup.tracking.retain(|key| key != &id);
                changed = true;
            }
        }
        match &self.drive {
            Ok(drive) => self.details(ui, drive),
            Err(reason) => ui.colored_label(ui.p.yellow, reason),
        }
        changed
    }
}

fn ports(motors: &[DriveMotor]) -> String {
    motors
        .iter()
        .map(|m| m.port.to_string())
        .collect::<Vec<_>>()
        .join(", ")
}
