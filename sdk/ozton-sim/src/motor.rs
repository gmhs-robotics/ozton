//! V5 Smart Motor

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{
    V5_DeviceMotorPid, V5MotorBrakeMode, V5MotorControlMode, V5MotorEncoderUnits, V5MotorGearset,
};

use crate::sim::{port_from_handle, world};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocitySet(device: V5_DeviceT, velocity: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.motors[port - 1];
        m.mode = V5MotorControlMode::kMotorControlModeVELOCITY;
        m.target_velocity_rpm = velocity;
        if velocity == 0 {
            m.hold_position_rev = m.position_rev;
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocityGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].target_velocity_rpm)
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorActualVelocityGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].velocity_rpm)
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
pub extern "C" fn vexDeviceMotorModeSet(device: V5_DeviceT, mode: V5MotorControlMode) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].mode = mode;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorModeGet(device: V5_DeviceT) -> V5MotorControlMode {
    let Some(port) = port_from_handle(device) else {
        return V5MotorControlMode::kMotorControlModeOFF;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].mode)
        .unwrap_or(V5MotorControlMode::kMotorControlModeOFF)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPwmSet(device: V5_DeviceT, pwm: i32) {
    let mv = (pwm.clamp(-127, 127) as f64 / 127.0 * 12000.0).round() as i32;
    vexDeviceMotorVoltageSet(device, mv);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPwmGet(device: V5_DeviceT) -> i32 {
    let mv = vexDeviceMotorVoltageGet(device);
    ((mv as f64 / 12000.0) * 127.0).round().clamp(-127.0, 127.0) as i32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentLimitSet(device: V5_DeviceT, limit: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].current_limit_ma = limit.max(0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentLimitGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 2500;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].current_limit_ma)
        .unwrap_or(2500)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| (w.motors[port - 1].current_a * 1000.0).round() as i32)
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
            let m = &w.motors[port - 1];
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
        .map(|w| w.motors[port - 1].torque_nm.abs())
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorEfficiencyGet(_device: V5_DeviceT) -> c_double {
    75.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorTemperatureGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 25.0;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].temperature_c)
        .unwrap_or(25.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorOverTempFlagGet(_device: V5_DeviceT) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorCurrentLimitFlagGet(_device: V5_DeviceT) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorZeroVelocityFlagGet(device: V5_DeviceT) -> bool {
    vexDeviceMotorActualVelocityGet(device).abs() < 0.5
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorZeroPositionFlagGet(_device: V5_DeviceT) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorReverseFlagSet(device: V5_DeviceT, reverse: bool) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].reverse = reverse;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorReverseFlagGet(device: V5_DeviceT) -> bool {
    let Some(port) = port_from_handle(device) else {
        return false;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].reverse)
        .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorEncoderUnitsSet(device: V5_DeviceT, units: V5MotorEncoderUnits) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].units = units;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorEncoderUnitsGet(device: V5_DeviceT) -> V5MotorEncoderUnits {
    let Some(port) = port_from_handle(device) else {
        return V5MotorEncoderUnits::kMotorEncoderCounts;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].units)
        .unwrap_or(V5MotorEncoderUnits::kMotorEncoderCounts)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorBrakeModeSet(device: V5_DeviceT, mode: V5MotorBrakeMode) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.motors[port - 1];
        m.brake_mode = mode;
        m.hold_position_rev = m.position_rev;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorBrakeModeGet(device: V5_DeviceT) -> V5MotorBrakeMode {
    let Some(port) = port_from_handle(device) else {
        return V5MotorBrakeMode::kV5MotorBrakeModeCoast;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].brake_mode)
        .unwrap_or(V5MotorBrakeMode::kV5MotorBrakeModeCoast)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionSet(device: V5_DeviceT, position: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].set_position_in_units(position);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].position_in_units())
        .unwrap_or(0.0)
}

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
    if !timestamp.is_null() {
        // SAFETY: caller provides a valid pointer if non-null.
        unsafe {
            *timestamp = w.elapsed_ms().max(1);
        }
    }
    let m = &w.motors[port - 1];
    (m.position_rev * m.ticks_per_rev()).round() as i32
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
            let m = &w.motors[port - 1];
            match m.units {
                V5MotorEncoderUnits::kMotorEncoderDegrees => m.target_position_rev * 360.0,
                V5MotorEncoderUnits::kMotorEncoderRotations => m.target_position_rev,
                _ => m.target_position_rev * m.ticks_per_rev(),
            }
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorServoTargetSet(device: V5_DeviceT, position: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.motors[port - 1];
        m.mode = V5MotorControlMode::kMotorControlModeSERVO;
        m.target_position_rev = match m.units {
            V5MotorEncoderUnits::kMotorEncoderDegrees => position / 360.0,
            V5MotorEncoderUnits::kMotorEncoderRotations => position,
            _ => position / m.ticks_per_rev(),
        };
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
        let m = &mut w.motors[port - 1];
        m.mode = V5MotorControlMode::kMotorControlModePROFILE;
        m.target_velocity_rpm = velocity;
        m.target_position_rev = match m.units {
            V5MotorEncoderUnits::kMotorEncoderDegrees => position / 360.0,
            V5MotorEncoderUnits::kMotorEncoderRotations => position,
            _ => position / m.ticks_per_rev(),
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorRelativeTargetSet(
    device: V5_DeviceT,
    position: c_double,
    velocity: i32,
) {
    let current = vexDeviceMotorPositionGet(device);
    vexDeviceMotorAbsoluteTargetSet(device, current + position, velocity);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorFaultsGet(_device: V5_DeviceT) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorFlagsGet(_device: V5_DeviceT) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageSet(device: V5_DeviceT, voltage: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let m = &mut w.motors[port - 1];
        m.mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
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
        .map(|w| (w.motors[port - 1].applied_voltage_v * 1000.0).round() as i32)
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorGearingSet(device: V5_DeviceT, gearset: V5MotorGearset) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].gearset = gearset;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorGearingGet(device: V5_DeviceT) -> V5MotorGearset {
    let Some(port) = port_from_handle(device) else {
        return V5MotorGearset::kMotorGearSet_18;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].gearset)
        .unwrap_or(V5MotorGearset::kMotorGearSet_18)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageLimitSet(device: V5_DeviceT, limit: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.motors[port - 1].voltage_limit_mv = limit.max(0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVoltageLimitGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 12000;
    };
    world()
        .lock()
        .map(|w| w.motors[port - 1].voltage_limit_mv)
        .unwrap_or(12000)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocityUpdate(device: V5_DeviceT, velocity: i32) {
    vexDeviceMotorVelocitySet(device, velocity);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionPidSet(_device: V5_DeviceT, _pid: *mut V5_DeviceMotorPid) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocityPidSet(_device: V5_DeviceT, _pid: *mut V5_DeviceMotorPid) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorExternalProfileSet(
    _device: V5_DeviceT,
    _position: c_double,
    _velocity: i32,
) {
}
