use super::*;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPwmSet(device: V5_DeviceT, pwm: i32) {
    let mv = (f64::from(pwm.clamp(-127, 127)) / 127.0 * 12000.0).round() as i32;
    vexDeviceMotorVoltageSet(device, mv);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPwmGet(device: V5_DeviceT) -> i32 {
    let mv = vexDeviceMotorVoltageGet(device);
    ((f64::from(mv) / 12000.0) * 127.0)
        .round()
        .clamp(-127.0, 127.0) as i32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentLimitSet(device: V5_DeviceT, limit: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.physics.motors[port - 1].current_limit_ma = limit.max(0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentLimitGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 2500;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].current_limit_ma)
        .unwrap_or(2500)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| (w.physics.motors[port - 1].current_a * 1000.0).round() as i32)
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPowerGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| {
            let m = &w.physics.motors[port - 1];
            (m.torque_nm * m.velocity_rpm * core::f64::consts::TAU / 60.0).abs()
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorTorqueGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].torque_nm.abs())
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorEfficiencyGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| {
            let m = &w.physics.motors[port - 1];
            let mech_w = (m.torque_nm * m.velocity_rpm * core::f64::consts::TAU / 60.0).abs();
            let elec_w = (m.applied_voltage_v * m.current_a).abs();
            if elec_w > 0.05 {
                (mech_w / elec_w * 100.0).clamp(0.0, 100.0)
            } else {
                0.0
            }
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageSet(device: V5_DeviceT, voltage: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.physics.motors[port - 1];
        if voltage == 0 && (m.mode != MotorControlMode::Voltage || m.target_voltage_mv != 0) {
            m.hold_position_rev = m.position_rev;
        }
        m.mode = MotorControlMode::Voltage;
        m.target_voltage_mv = voltage;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| (w.physics.motors[port - 1].applied_voltage_v * 1000.0).round() as i32)
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageLimitSet(device: V5_DeviceT, limit: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.physics.motors[port - 1].voltage_limit_mv = limit.max(0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageLimitGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 12000;
    };
    world()
        .lock()
        .map(|w| w.physics.motors[port - 1].voltage_limit_mv)
        .unwrap_or(12000)
}
