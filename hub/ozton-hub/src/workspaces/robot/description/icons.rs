use ozton_robot::{DeviceKind, MotorKind};
pub(super) fn motor_ratio_label(kind: MotorKind) -> (&'static str, &'static str) {
    match kind {
        MotorKind::Red => ("36:1", "100 rpm"),
        MotorKind::Green => ("18:1", "200 rpm"),
        MotorKind::Blue => ("6:1", "600 rpm"),
        MotorKind::Exp => ("EXP", "5.5W"),
    }
}

pub(super) fn device_title(kind: DeviceKind) -> &'static str {
    match kind {
        DeviceKind::Motor => "Motor",
        DeviceKind::Rotation => "Rotation",
        DeviceKind::Inertial => "Inertial",
        DeviceKind::Distance => "Distance",
        DeviceKind::Radio => "Radio",
    }
}

pub(super) fn device_subtitle(kind: DeviceKind) -> &'static str {
    match kind {
        DeviceKind::Motor => "V5 Smart Motor",
        DeviceKind::Rotation => "Rotation Sensor",
        DeviceKind::Inertial => "IMU / Heading",
        DeviceKind::Distance => "Range Sensor",
        DeviceKind::Radio => "V5 Radio Link",
    }
}
