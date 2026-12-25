use super::*;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorTemperatureGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 25.0;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].temperature_c)
        .unwrap_or(25.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorOverTempFlagGet(device: V5_DeviceT) -> bool {
    let Some(port) = port_from_handle(device) else {
        return false;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].over_temp_flag())
        .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentLimitFlagGet(device: V5_DeviceT) -> bool {
    let Some(port) = port_from_handle(device) else {
        return false;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].current_limit_flag())
        .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorZeroVelocityFlagGet(device: V5_DeviceT) -> bool {
    vexDeviceMotorActualVelocityGet(device).abs() < 0.5
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorZeroPositionFlagGet(device: V5_DeviceT) -> bool {
    let Some(port) = port_from_handle(device) else {
        return false;
    };
    world()
        .lock()
        .map(|w| {
            let m = &w.physics.motors[port - 1];
            match m.mode {
                MotorControlMode::Position | MotorControlMode::Profile => {
                    (m.target_position_rev - m.position_rev).abs() < 0.005
                }
                _ => m.position_rev.abs() < 1e-4,
            }
        })
        .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorFaultsGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| {
            let m = &w.physics.motors[port - 1];
            let mut flags = 0u32;
            if m.over_temp_flag() {
                flags |= 0x01;
            }
            if m.current_limit_flag() {
                flags |= 0x04;
            }
            flags
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorFlagsGet(_device: V5_DeviceT) -> u32 {
    0
}
