use ozton_simulator::spec::{SensorKind, SimRobotSpec};
use vex_sdk::{V5_DeviceT, V5_DeviceType};

use super::SimWorld;

pub const INTERNAL_ADI_PORT: usize = 22;

pub fn handle_from_index(index: u32) -> V5_DeviceT {
    ((index as usize) + 1) as V5_DeviceT
}

pub fn port_from_handle(device: V5_DeviceT) -> Option<usize> {
    let raw = device as usize;
    if (1..=21).contains(&raw) {
        Some(raw)
    } else {
        None
    }
}

/// Map a 1-based Smart Port (`1..=21`, or `22` for Brain built-in ADI) to its `V5_DeviceType`.
pub fn port_device_type_for_spec(robot: &SimRobotSpec, port_1based: usize) -> V5_DeviceType {
    if port_1based == INTERNAL_ADI_PORT {
        return V5_DeviceType::kDeviceTypeAdiSensor;
    }
    let Ok(port_u8) = u8::try_from(port_1based) else {
        return V5_DeviceType::kDeviceTypeNoSensor;
    };
    if !(1..=21).contains(&port_u8) {
        return V5_DeviceType::kDeviceTypeNoSensor;
    }
    if robot.motors.iter().any(|m| m.port == port_u8) {
        return V5_DeviceType::kDeviceTypeMotorSensor;
    }
    for s in &robot.sensors {
        if s.port == port_u8 {
            return match s.kind {
                SensorKind::Radio => V5_DeviceType::kDeviceTypeRadioSensor,
                SensorKind::Imu => V5_DeviceType::kDeviceTypeImuSensor,
                SensorKind::Distance => V5_DeviceType::kDeviceTypeDistanceSensor,
                SensorKind::Rotation { .. } => V5_DeviceType::kDeviceTypeAbsEncSensor,
            };
        }
    }
    V5_DeviceType::kDeviceTypeNoSensor
}

impl SimWorld {
    pub fn port_device_type(&self, port_1based: usize) -> V5_DeviceType {
        if self.adi_expanders.contains_key(&port_1based) {
            return V5_DeviceType::kDeviceTypeAdiSensor;
        }
        if port_1based
            .checked_sub(1)
            .and_then(|index| self.serial_ports.get(index))
            == Some(&true)
        {
            return V5_DeviceType::kDeviceTypeGenericSerial;
        }
        port_device_type_for_spec(&self.physics.robot, port_1based)
    }
}
