use super::*;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocitySet(device: V5_DeviceT, velocity: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.physics.motors[port - 1];
        if velocity == 0 && (m.mode != MotorControlMode::Velocity || m.target_velocity_rpm != 0) {
            m.hold_position_rev = m.position_rev;
        }
        m.mode = MotorControlMode::Velocity;
        m.target_velocity_rpm = velocity;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocityGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].target_velocity_rpm)
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorActualVelocityGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| {
            w.physics.motors[port - 1].encoder_rpm(
                w.physics
                    .sensors
                    .encoders
                    .get(&(port as u8))
                    .copied()
                    .unwrap_or_default(),
            )
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorDirectionGet(device: V5_DeviceT) -> i32 {
    let vel = vexDeviceMotorActualVelocityGet(device);
    if vel > 0.5 {
        1
    } else if vel < -0.5 {
        -1
    } else {
        0
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocityUpdate(device: V5_DeviceT, velocity: i32) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        let motor = &mut w.physics.motors[port - 1];
        if motor.mode == MotorControlMode::Profile {
            motor.target_velocity_rpm = velocity;
        }
    }
}
