use super::*;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionSet(device: V5_DeviceT, position: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let units = w.motor_units[port - 1];
        let m = &mut w.physics.motors[port - 1];
        let rev = units_to_rev(position, units, m);
        m.set_position_rev(rev);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| {
            let units = w.motor_units[port - 1];
            let m = &w.physics.motors[port - 1];
            rev_to_units(
                m.encoder_position(
                    w.physics
                        .sensors
                        .encoders
                        .get(&(port as u8))
                        .copied()
                        .unwrap_or_default(),
                ),
                units,
                m,
            )
        })
        .unwrap_or(0.0)
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceMotorPositionRawGet(
    device: V5_DeviceT,
    timestamp: *mut u32,
) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    let Ok(w) = world().lock() else {
        return 0;
    };
    let sample = w
        .physics
        .sensors
        .encoders
        .get(&(port as u8))
        .copied()
        .unwrap_or_default();
    if !timestamp.is_null() {
        // SAFETY: caller provides a valid pointer if non-null.
        unsafe {
            *timestamp = sample.timestamp_ms.max(1);
        }
    }
    let m = &w.physics.motors[port - 1];
    (m.encoder_position(sample) * m.ticks_per_rev()).round() as i32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionReset(device: V5_DeviceT) {
    vexDeviceMotorPositionSet(device, 0.0);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorTargetGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| {
            let units = w.motor_units[port - 1];
            let m = &w.physics.motors[port - 1];
            rev_to_units(m.target_position_rev, units, m)
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorServoTargetSet(device: V5_DeviceT, position: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let units = w.motor_units[port - 1];
        let m = &mut w.physics.motors[port - 1];
        m.mode = MotorControlMode::Position;
        m.target_position_rev = units_to_rev(position, units, m);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorAbsoluteTargetSet(
    device: V5_DeviceT,
    position: c_double,
    velocity: i32,
) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let units = w.motor_units[port - 1];
        let m = &mut w.physics.motors[port - 1];
        m.mode = MotorControlMode::Profile;
        m.target_velocity_rpm = velocity;
        m.target_position_rev = units_to_rev(position, units, m);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorRelativeTargetSet(
    device: V5_DeviceT,
    position: c_double,
    velocity: i32,
) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        let units = w.motor_units[port - 1];
        let m = &mut w.physics.motors[port - 1];
        m.mode = MotorControlMode::Profile;
        m.target_velocity_rpm = velocity;
        m.target_position_rev = m.position_rev + units_to_rev(position, units, m);
    }
}
