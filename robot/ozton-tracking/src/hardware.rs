//! Read-only telemetry for connected V5 smart motors, rotation sensors, and distance sensors.
//! No SmartPort or device wrapper is constructed, and no device state is changed.
use std::cell::RefCell;

use ozton_diagnostics::{channel_enabled, serial::Frame};
use vex_sdk::{
    V5_DeviceType, V5_MAX_DEVICE_PORTS, V5MotorControlMode, V5MotorEncoderUnits,
    vexDeviceAbsEncPositionGet, vexDeviceAbsEncVelocityGet, vexDeviceDistanceConfidenceGet,
    vexDeviceDistanceDistanceGet, vexDeviceGetByIndex, vexDeviceGetStatus,
    vexDeviceMotorActualVelocityGet, vexDeviceMotorBrakeModeGet, vexDeviceMotorCurrentGet,
    vexDeviceMotorCurrentLimitFlagGet, vexDeviceMotorEncoderUnitsGet, vexDeviceMotorModeGet,
    vexDeviceMotorOverTempFlagGet, vexDeviceMotorPositionGet, vexDeviceMotorTargetGet,
    vexDeviceMotorTemperatureGet, vexDeviceMotorTorqueGet, vexDeviceMotorVelocityGet,
    vexDeviceMotorVoltageGet,
};
use vexide::smart::motor::MotorControl;

mod shafts {
    //! Read-only motion capture independent of the slower health report.
    use ozton_log::{Value, shaft};
    use vex_sdk::{
        V5_DeviceT, V5MotorGearset, vexDeviceAbsEncReverseFlagGet, vexDeviceMotorGearingGet,
        vexDeviceMotorReverseFlagGet,
    };
    use vexide::smart::motor::Gearset;

    use super::*;

    /// The SDK uses the configured cartridge's ticks for counts, including
    /// software-tared positions and position controller targets.
    pub(super) unsafe fn degrees_per_unit(device: V5_DeviceT) -> f64 {
        // SAFETY: the caller checked the port type and handle.
        unsafe {
            match vexDeviceMotorEncoderUnitsGet(device) {
                V5MotorEncoderUnits::kMotorEncoderDegrees => 1.,
                V5MotorEncoderUnits::kMotorEncoderRotations => 360.,
                V5MotorEncoderUnits::kMotorEncoderCounts => {
                    match vexDeviceMotorGearingGet(device) {
                        gear @ (V5MotorGearset::kMotorGearSet_06
                        | V5MotorGearset::kMotorGearSet_18
                        | V5MotorGearset::kMotorGearSet_36) => {
                            360. / f64::from(Gearset::from(gear).ticks_per_revolution())
                        }
                        _ => f64::NAN,
                    }
                }
                _ => f64::NAN,
            }
        }
    }

    pub fn sample_shafts(frame: Frame, block: &mut Vec<u8>) {
        block.clear();
        for (index, kind) in devices().into_iter().take(21).enumerate() {
            let sensor = kind == V5_DeviceType::kDeviceTypeAbsEncSensor;
            if !(sensor && channel_enabled("ROTATION")
                || kind == V5_DeviceType::kDeviceTypeMotorSensor && channel_enabled("MOTOR"))
            {
                continue;
            }
            // SAFETY: read-only calls on a non-null Smart Port of the matching type.
            let (position, velocity, voltage, reversed) = unsafe {
                let device = vexDeviceGetByIndex(index as u32);
                if device.is_null() {
                    continue;
                }
                if sensor {
                    let (position, velocity) = rotation_degrees(
                        vexDeviceAbsEncPositionGet(device),
                        vexDeviceAbsEncVelocityGet(device),
                    );
                    (
                        position,
                        velocity,
                        f32::NAN,
                        vexDeviceAbsEncReverseFlagGet(device),
                    )
                } else {
                    (
                        vexDeviceMotorPositionGet(device) * degrees_per_unit(device),
                        vexDeviceMotorActualVelocityGet(device) * 6.,
                        vexDeviceMotorVoltageGet(device) as f32 / 1000.,
                        vexDeviceMotorReverseFlagGet(device),
                    )
                }
            };
            shaft::Sample {
                port: (index + 1) as u8,
                rotation_sensor: sensor,
                reversed,
                position: position.to_radians() as f32,
                velocity: velocity.to_radians() as f32,
                voltage,
            }
            .append(block);
        }
        if !block.is_empty() {
            frame.typed(
                ozton_diagnostics::serial::Level::Debug,
                shaft::KIND,
                [(shaft::FIELD, Value::Bytes(block))],
            );
        }
    }

    #[test]
    fn v5_rotation_position_and_speed_have_different_units() {
        // A shaft moving at -900 deg/s advances -18 deg in a 20 ms frame.
        let (start, speed) = rotation_degrees(-38_496, -900);
        let (end, _) = rotation_degrees(-40_296, -900);
        assert!((end - start - speed * 0.020).abs() < 1e-9);
    }
}
pub use shafts::sample_shafts;

// V5 reports shaft position in centidegrees but speed in degrees per second.
// Preserve the SDK sign in both the health and high-rate shaft records.
fn rotation_degrees(position: i32, velocity: i32) -> (f64, f64) {
    (f64::from(position) / 100., f64::from(velocity))
}

/// Whether automatic reporting needs the V5 device table.
pub const SAMPLING_ENABLED: bool =
    channel_enabled("MOTOR") || channel_enabled("DISTANCE") || channel_enabled("ROTATION");

std::thread_local! {
    static PORT_LABELS: RefCell<[Option<&'static str>; 21]> = const { RefCell::new([None; 21]) };
}

/// Register human-readable device names from the robot manifest for automatic telemetry.
pub fn set_port_labels(entries: impl IntoIterator<Item = (u8, &'static str)>) {
    if !SAMPLING_ENABLED {
        return;
    }
    PORT_LABELS.with(|labels| {
        let mut labels = labels.borrow_mut();
        for (port, label) in entries {
            if (1..=21).contains(&port) {
                labels[usize::from(port - 1)] = Some(label);
            }
        }
    });
}

fn port_name(index: usize, buf: &mut String) {
    buf.clear();
    let custom = PORT_LABELS.with(|labels| labels.borrow()[index]);
    if let Some(label) = custom {
        buf.push_str(label);
    } else {
        use core::fmt::Write;
        let _ = write!(buf, "port_{}", index + 1);
    }
}

/// Discover connected motors, rotation sensors, and distance sensors from one device table
/// snapshot and report measured values automatically.
pub fn sample(frame: Frame) {
    if !SAMPLING_ENABLED {
        return;
    }
    let devices = devices();
    let targets = const { channel_enabled("MOTOR") }.then(crate::odometric::command_targets);
    let mut name_buf = String::new();
    for (index, kind) in devices.iter().take(21).enumerate() {
        if const { channel_enabled("DISTANCE") }
            && *kind == V5_DeviceType::kDeviceTypeDistanceSensor
        {
            let port = index + 1;
            // SAFETY: valid smart-port index for a distance sensor; read-only SDK calls.
            let sample = unsafe {
                let device = vexDeviceGetByIndex(index as u32);
                if device.is_null() {
                    continue;
                }
                (
                    vexDeviceDistanceDistanceGet(device),
                    vexDeviceDistanceConfidenceGet(device),
                )
            };
            port_name(index, &mut name_buf);
            use ozton_diagnostics::serial::Level;
            use ozton_log::Value;
            frame.typed(
                Level::Debug,
                "DISTANCE",
                [
                    ("name", Value::Text(&name_buf)),
                    ("port", Value::Unsigned(port as u64)),
                    ("raw_mm", Value::Unsigned(u64::from(sample.0))),
                    ("confidence", Value::Unsigned(u64::from(sample.1))),
                ],
            );
            continue;
        }
        if const { channel_enabled("ROTATION") } && *kind == V5_DeviceType::kDeviceTypeAbsEncSensor
        {
            let port = index + 1;
            // SAFETY: the table identifies a rotation sensor on a valid port.
            // These are raw SDK readings, not the application's calibrated axis.
            let sample = unsafe {
                let device = vexDeviceGetByIndex(index as u32);
                if device.is_null() {
                    continue;
                }
                rotation_degrees(
                    vexDeviceAbsEncPositionGet(device),
                    vexDeviceAbsEncVelocityGet(device),
                )
            };
            port_name(index, &mut name_buf);
            use ozton_diagnostics::serial::Level;
            use ozton_log::Value;
            frame.typed(
                Level::Debug,
                "ROTATION",
                [
                    ("name", Value::Text(&name_buf)),
                    ("port", Value::Unsigned(port as u64)),
                    ("raw_position_deg", Value::measurement(sample.0)),
                    ("raw_velocity_dps", Value::measurement(sample.1)),
                ],
            );
            continue;
        }
        let Some(targets) = &targets else { continue };
        if *kind != V5_DeviceType::kDeviceTypeMotorSensor {
            continue;
        }
        let port = index + 1;
        // SAFETY: the status snapshot identifies a motor on this valid smart port.
        // Only read SDK telemetry; never acquire ownership or issue a motor command.
        let sample = unsafe {
            let device = vexDeviceGetByIndex(index as u32);
            if device.is_null() {
                continue;
            }
            let mode = vexDeviceMotorModeGet(device);
            let degrees = shafts::degrees_per_unit(device);
            let target_rpm = match mode {
                V5MotorControlMode::kMotorControlModeVELOCITY
                | V5MotorControlMode::kMotorControlModePROFILE => {
                    f64::from(vexDeviceMotorVelocityGet(device))
                }
                _ => f64::NAN,
            };
            let target_deg = match mode {
                V5MotorControlMode::kMotorControlModeSERVO
                | V5MotorControlMode::kMotorControlModePROFILE => {
                    degrees * vexDeviceMotorTargetGet(device)
                }
                _ => f64::NAN,
            };
            (
                f64::from(vexDeviceMotorVoltageGet(device)) / 1000.0,
                f64::from(vexDeviceMotorCurrentGet(device)) / 1000.0,
                vexDeviceMotorTemperatureGet(device),
                vexDeviceMotorActualVelocityGet(device),
                vexDeviceMotorTorqueGet(device),
                degrees * vexDeviceMotorPositionGet(device),
                mode.0,
                vexDeviceMotorBrakeModeGet(device).0,
                target_rpm,
                target_deg,
                vexDeviceMotorOverTempFlagGet(device),
                vexDeviceMotorCurrentLimitFlagGet(device),
            )
        };
        let (
            volts,
            current,
            temperature,
            rpm,
            torque,
            position,
            mode,
            brake,
            target_rpm,
            target_deg,
            over_temp,
            current_limited,
        ) = sample;
        let (command_mode, request_v, request_rpm, request_deg) = match targets[index] {
            Some(MotorControl::Brake(_)) => ("brake", 0.0, 0.0, f64::NAN),
            Some(MotorControl::Voltage(v)) => ("voltage", v, f64::NAN, f64::NAN),
            Some(MotorControl::Velocity(v)) => ("velocity", f64::NAN, f64::from(v), f64::NAN),
            Some(MotorControl::Position(angle, v)) => {
                ("position", f64::NAN, f64::from(v), angle.as_degrees())
            }
            None => ("sdk", f64::NAN, target_rpm, target_deg),
        };
        port_name(index, &mut name_buf);
        let safe_name = ozton_diagnostics::serial::field(&name_buf);
        frame.row("MOTOR", format_args!(
            "name={safe_name},port={port},measured_v={volts:.3},current_a={current:.3},temp_c={temperature:.2},rpm={rpm:.2},torque_nm={torque:.4},request_v={request_v:.3},position_deg={position:.3},command_mode={command_mode},request_rpm={request_rpm},request_deg={request_deg},brake_mode=sdk_{brake},sdk_mode={mode},over_temp={over_temp},current_limited={current_limited}"
        ));
    }
}

fn devices() -> [V5_DeviceType; V5_MAX_DEVICE_PORTS] {
    let mut devices = [V5_DeviceType::kDeviceTypeNoSensor; V5_MAX_DEVICE_PORTS];
    // SAFETY: the buffer has the SDK's maximum device table length.
    unsafe {
        vexDeviceGetStatus(devices.as_mut_ptr());
    }
    devices
}
