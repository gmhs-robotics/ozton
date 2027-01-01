//! Resolve the current editor revision, including unsaved wheel and wiring edits.
use ozton_robot::{
    assembly::{DifferentialHardware, DriveMode, DriveMotor, TrackingSensor},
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
        let setup = &mut bundle.hardware.drivetrain;
        let mut changed = false;
        ui.panel(|ui| {
            ui.segmented(|ui| {
                changed |= ui.seg(&mut setup.mode, DriveMode::Auto, "Auto");
                changed |= ui.seg(&mut setup.mode, DriveMode::Differential, "Differential");
                changed |= ui.seg(&mut setup.mode, DriveMode::Manual, "Manual");
            });
            if setup.mode == DriveMode::Manual {
                ui.weak("Use individual Smart Ports in Rust. CAD still supplies the mounts and footprint.");
                return;
            }
            match &self.drive {
                Ok(drive) => {
                    if setup.mode == DriveMode::Auto {
                        ui.colored_label(ui.p.green, "Differential detected");
                    } else {
                        ui.weak("Firmware builds require a complete differential drive.");
                    }
                    self.details(ui, drive);
                    changed |= ui.toggle(&mut setup.motor_balance, "Balance motor output");
                }
                Err(reason) => {
                    let status = if setup.mode == DriveMode::Auto {
                        "No differential drive detected"
                    } else {
                        "Incomplete differential drive"
                    };
                    ui.colored_label(ui.p.yellow, status);
                    ui.weak(reason);
                }
            }
        });
        if setup.mode == DriveMode::Manual {
            return changed;
        }
        ui.card_section("Tracking sources", true, |ui| {
            if self.drive.is_ok() {
                ui.weak(
                    "Drive encoders are included. Uncheck a sensor to use its port separately.",
                );
            }
            for (id, part) in &bundle.hardware.components {
                let Some(port) = part.smart_port else {
                    continue;
                };
                if part.mount.is_none()
                    || !matches!(
                        part.kind,
                        DeviceKind::Distance | DeviceKind::Rotation | DeviceKind::Inertial
                    )
                {
                    continue;
                }
                let mut selected = !setup.excluded_sensors.contains(id);
                let source = self
                    .drive
                    .as_ref()
                    .ok()
                    .and_then(|d| d.sensors.iter().find(|s| s.port() == port));
                if source.is_none() && selected && self.drive.is_ok() {
                    continue;
                }
                let name = part.label.as_deref().unwrap_or(match part.kind {
                    DeviceKind::Distance => "Distance",
                    DeviceKind::Inertial => "IMU",
                    _ => "Tracking wheel",
                });
                if ui.toggle(&mut selected, format!("{name} · {port}")) {
                    if selected {
                        setup.excluded_sensors.remove(id);
                    } else {
                        setup.excluded_sensors.insert(id.clone());
                    }
                    changed = true;
                }
                if let Some(TrackingSensor::Wheel { diameter_m, .. }) = source {
                    ui.readout(
                        "Effective diameter",
                        format!("{:.2} in", diameter_m / 0.0254),
                    );
                }
            }
        });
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
