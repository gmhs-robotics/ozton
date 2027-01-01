//! Resolve the current editor revision, including unsaved wheel and wiring edits.
use ozton_robot::{
    assembly::{DifferentialHardware, DriveMotor, TrackingSensor},
    calibration::Calibration,
};
use ozton_robot_model::RobotCadBundle;

use crate::Form;

pub(in crate::workspaces::robot) struct Preview {
    revision: u64,
    calibration: Option<Calibration>,
    drive: Result<DifferentialHardware, String>,
}

impl Preview {
    pub fn show(
        cache: &mut Option<Self>,
        ui: &mut Form,
        bundle: &RobotCadBundle,
        revision: u64,
        profile: Option<&Calibration>,
    ) {
        if let Some(cached) = cache
            .as_ref()
            .filter(|c| c.revision == revision && c.calibration.as_ref() == profile)
        {
            cached.render(ui);
            return;
        }
        let preview = Self {
            revision,
            calibration: profile.cloned(),
            drive: bundle
                .differential_hardware(profile.cloned().unwrap_or_default())
                .map_err(|e| e.to_string()),
        };
        cache.insert(preview).render(ui)
    }

    pub(in crate::workspaces::robot) fn wheels(
        &self,
        revision: u64,
    ) -> Option<&std::collections::BTreeSet<Vec<String>>> {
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
        for sensor in &drive.sensors {
            if let TrackingSensor::Wheel { diameter_m, .. } = sensor {
                ui.readout(
                    &format!("P{} · Effective diameter", sensor.port()),
                    format!("{:.2} in", diameter_m / 0.0254),
                );
            }
        }
    }

    fn render(&self, ui: &mut Form) {
        match &self.drive {
            Ok(drive) => self.details(ui, drive),
            Err(reason) => ui.colored_label(ui.p.yellow, reason),
        }
    }
}

fn ports(motors: &[DriveMotor]) -> String {
    motors
        .iter()
        .map(|m| m.port.to_string())
        .collect::<Vec<_>>()
        .join(", ")
}
