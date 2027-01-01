use ozton_robot::{calibration::Calibration, Device, DeviceKind, Robot};
use ozton_robot_model::RobotCadBundle;

use super::{dynamics, motors, sensors, smart_port, Data, Report};

pub struct FitContext<'a> {
    pub data: &'a Data<'a>,
    pub robot: &'a Robot,
    pub model: Option<(&'a RobotCadBundle, &'a Calibration)>,
}

/// Each method contributes its own measurements and explains skipped fits.
/// Replay runs last so it can evaluate the measured motor and power models.
pub type CalibrationMethod = fn(&FitContext<'_>, &mut Report);

pub const DEFAULT_METHODS: &[CalibrationMethod] = &[
    sensors::power,
    smart_port::links,
    motors::fit,
    sensors::ranges,
    sensors::gyros,
    sensors::rotation_travel,
    dynamics::command_replay,
];

impl FitContext<'_> {
    pub fn devices(
        &self,
        report: &mut Report,
        accepts: impl Fn(DeviceKind) -> bool,
        mut fit: impl FnMut(&Device, &mut Calibration, &mut Vec<String>),
    ) {
        let mut devices: Vec<_> = self.robot.devices.iter().collect();
        devices.sort_by_key(|(_, device)| device.port);
        for (name, device) in devices {
            if !accepts(device.kind) {
                continue;
            }
            let title = format!("Port {} · {}", device.port, device.display_label(name));
            let mut lines = Vec::new();
            fit(device, &mut report.profile, &mut lines);
            if let Some((_, existing)) = report
                .sections
                .iter_mut()
                .find(|(label, _)| label == &title)
            {
                existing.extend(lines);
            } else if !lines.is_empty() {
                report.sections.push((title, lines));
            }
        }
    }
}
