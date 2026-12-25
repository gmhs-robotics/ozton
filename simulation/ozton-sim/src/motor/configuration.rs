use super::*;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorModeSet(device: V5_DeviceT, mode: V5MotorControlMode) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.physics.motors[port - 1].mode = to_core_mode(mode);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorModeGet(device: V5_DeviceT) -> V5MotorControlMode {
    let Some(port) = port_from_handle(device) else {
        return V5MotorControlMode::kMotorControlModeOFF;
    };
    world()
        .lock()
        .map(|w| from_core_mode(w.physics.motors[port - 1].mode))
        .unwrap_or(V5MotorControlMode::kMotorControlModeOFF)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorReverseFlagSet(device: V5_DeviceT, reverse: bool) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let motor = &mut w.physics.motors[port - 1];
        if motor.reverse != reverse {
            motor.reverse = reverse;
            motor.velocity_rpm = -motor.velocity_rpm;
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorReverseFlagGet(device: V5_DeviceT) -> bool {
    let Some(port) = port_from_handle(device) else {
        return false;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].reverse)
        .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorEncoderUnitsSet(device: V5_DeviceT, units: V5MotorEncoderUnits) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motor_units[port - 1] = units;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorEncoderUnitsGet(device: V5_DeviceT) -> V5MotorEncoderUnits {
    let Some(port) = port_from_handle(device) else {
        return V5MotorEncoderUnits::kMotorEncoderCounts;
    };
    world()
        .lock()
        .map(|w| w.motor_units[port - 1])
        .unwrap_or(V5MotorEncoderUnits::kMotorEncoderCounts)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorBrakeModeSet(device: V5_DeviceT, mode: V5MotorBrakeMode) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.physics.motors[port - 1];
        let mode = to_core_brake(mode);
        if m.brake_mode != mode {
            m.brake_mode = mode;
            m.hold_position_rev = m.position_rev;
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorBrakeModeGet(device: V5_DeviceT) -> V5MotorBrakeMode {
    let Some(port) = port_from_handle(device) else {
        return V5MotorBrakeMode::kV5MotorBrakeModeCoast;
    };
    world()
        .lock()
        .map(|w| from_core_brake(w.physics.motors[port - 1].brake_mode))
        .unwrap_or(V5MotorBrakeMode::kV5MotorBrakeModeCoast)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorGearingSet(device: V5_DeviceT, gearset: V5MotorGearset) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.physics.motors[port - 1].set_gearset(to_core_gearset(gearset));
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorGearingGet(device: V5_DeviceT) -> V5MotorGearset {
    let Some(port) = port_from_handle(device) else {
        return V5MotorGearset::kMotorGearSet_18;
    };
    world()
        .lock()
        .map(|w| from_core_gearset(w.physics.motors[port - 1].gearset))
        .unwrap_or(V5MotorGearset::kMotorGearSet_18)
}
