use ozton_robot::{calibration::Calibration, Device, DeviceKind, Robot};
use ozton_robot_model::RobotCadBundle;

use super::{dynamics, motors, sensors, smart_port, Data};

pub struct FitContext<'a> {
    pub data: &'a Data<'a>,
    pub robot: &'a Robot,
    pub model: Option<&'a RobotCadBundle>,
    /// Project calibration with supported updates from earlier methods applied.
    pub current: &'a Calibration,
}

/// A method proposes supported measurements and reports the evidence behind them.
pub type CalibrationMethod = fn(&FitContext<'_>) -> MethodResult;

#[derive(Default)]
pub struct MethodResult {
    /// Partial profile merged into the proposal in registration order.
    pub update: Calibration,
    pub sections: Vec<(String, Vec<String>)>,
}

// Replay consumes the earlier motor and power measurements.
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
        accepts: impl Fn(DeviceKind) -> bool,
        mut fit: impl FnMut(&Device, &mut Calibration, &mut Vec<String>),
    ) -> MethodResult {
        let mut result = MethodResult::default();
        let mut devices: Vec<_> = self.robot.devices.iter().collect();
        devices.sort_by_key(|(_, device)| device.port);
        for (name, device) in devices {
            if !accepts(device.kind) {
                continue;
            }
            let title = format!("Port {} · {}", device.port, device.display_label(name));
            let mut lines = Vec::new();
            fit(device, &mut result.update, &mut lines);
            if !lines.is_empty() {
                result.sections.push((title, lines));
            }
        }
        result
    }
}
