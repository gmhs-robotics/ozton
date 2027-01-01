//! V5 Smart Motor

use core::ffi::c_double;

use ozton_simulator::motor::{MotorBrakeMode, MotorControlMode, MotorGearset, MotorState};
use vex_sdk::V5_DeviceT;
pub use vex_sdk::{
    V5_DeviceMotorPid, V5MotorBrakeMode, V5MotorControlMode, V5MotorEncoderUnits, V5MotorGearset,
};

use crate::sim::{port_from_handle, world};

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

fn to_core_gearset(g: V5MotorGearset) -> MotorGearset {
    match g {
        V5MotorGearset::kMotorGearSet_36 => MotorGearset::Red,
        V5MotorGearset::kMotorGearSet_06 => MotorGearset::Blue,
        _ => MotorGearset::Green,
    }
}

fn from_core_gearset(g: MotorGearset) -> V5MotorGearset {
    match g {
        MotorGearset::Red => V5MotorGearset::kMotorGearSet_36,
        MotorGearset::Blue => V5MotorGearset::kMotorGearSet_06,
        MotorGearset::Green | MotorGearset::Exp => V5MotorGearset::kMotorGearSet_18,
    }
}

fn to_core_brake(b: V5MotorBrakeMode) -> MotorBrakeMode {
    match b {
        V5MotorBrakeMode::kV5MotorBrakeModeBrake => MotorBrakeMode::Brake,
        V5MotorBrakeMode::kV5MotorBrakeModeHold => MotorBrakeMode::Hold,
        _ => MotorBrakeMode::Coast,
    }
}

fn from_core_brake(b: MotorBrakeMode) -> V5MotorBrakeMode {
    match b {
        MotorBrakeMode::Coast => V5MotorBrakeMode::kV5MotorBrakeModeCoast,
        MotorBrakeMode::Brake => V5MotorBrakeMode::kV5MotorBrakeModeBrake,
        MotorBrakeMode::Hold => V5MotorBrakeMode::kV5MotorBrakeModeHold,
    }
}

fn to_core_mode(m: V5MotorControlMode) -> MotorControlMode {
    match m {
        V5MotorControlMode::kMotorControlModeVELOCITY => MotorControlMode::Velocity,
        V5MotorControlMode::kMotorControlModeSERVO => MotorControlMode::Position,
        V5MotorControlMode::kMotorControlModePROFILE => MotorControlMode::Profile,
        V5MotorControlMode::kMotorControlModeUNDEFINED => MotorControlMode::Voltage,
        _ => MotorControlMode::Off,
    }
}

fn from_core_mode(m: MotorControlMode) -> V5MotorControlMode {
    match m {
        MotorControlMode::Off => V5MotorControlMode::kMotorControlModeOFF,
        MotorControlMode::Voltage => V5MotorControlMode::kMotorControlModeUNDEFINED,
        MotorControlMode::Velocity => V5MotorControlMode::kMotorControlModeVELOCITY,
        MotorControlMode::Position => V5MotorControlMode::kMotorControlModeSERVO,
        MotorControlMode::Profile => V5MotorControlMode::kMotorControlModePROFILE,
    }
}

fn rev_to_units(rev: f64, units: V5MotorEncoderUnits, m: &MotorState) -> f64 {
    match units {
        V5MotorEncoderUnits::kMotorEncoderDegrees => rev * 360.0,
        V5MotorEncoderUnits::kMotorEncoderRotations => rev,
        _ => rev * m.ticks_per_rev(),
    }
}

fn units_to_rev(val: f64, units: V5MotorEncoderUnits, m: &MotorState) -> f64 {
    match units {
        V5MotorEncoderUnits::kMotorEncoderDegrees => val / 360.0,
        V5MotorEncoderUnits::kMotorEncoderRotations => val,
        _ => val / m.ticks_per_rev(),
    }
}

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
