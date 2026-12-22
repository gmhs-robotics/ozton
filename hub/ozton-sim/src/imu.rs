//! V5 Inertial Sensor

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_DeviceImuAttitude, V5_DeviceImuQuaternion, V5_DeviceImuRaw};

use crate::sim::{port_from_handle, world};

const IMU_CALIBRATING: u32 = 0b0_0001;
const IMU_AUTO_CALIBRATED: u32 = 0b1_0000;

fn rpy_to_quat(roll: f64, pitch: f64, yaw: f64) -> (f64, f64, f64, f64) {
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();
    let a = sr * cp * cy - cr * sp * sy;
    let b = cr * sp * cy + sr * cp * sy;
    let c = cr * cp * sy - sr * sp * cy;
    let d = cr * cp * cy + sr * sp * sy;
    (a, b, c, d)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuReset(device: V5_DeviceT) {
    if let Ok(mut w) = world().lock() {
        let now_ms = w.elapsed_ms();
        if let Some(port) = port_from_handle(device) {
            w.physics.start_imu_calibration(port as u8, now_ms);
        }
    }
}

/// Unwrapped clockwise rotation in degrees (vexide: `imu.rotation()`).
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuHeadingGet(device: V5_DeviceT) -> c_double {
    let Ok(w) = world().lock() else {
        return 0.0;
    };
    let Some(imu) = port_from_handle(device).and_then(|p| w.physics.sensors.imus.get(&(p as u8)))
    else {
        return 0.0;
    };
    let rel_ccw = imu.sampled_heading_rad - imu.heading_zero_rad;
    -rel_ccw.to_degrees()
}

/// Wrapped clockwise heading in `[0, 360)` degrees (vexide: `imu.heading()`).
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuDegreesGet(device: V5_DeviceT) -> c_double {
    vexDeviceImuHeadingGet(device).rem_euclid(360.0)
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceImuQuaternionGet(
    device: V5_DeviceT,
    data: *mut V5_DeviceImuQuaternion,
) {
    if data.is_null() {
        return;
    }
    let Ok(w) = world().lock() else {
        return;
    };
    let Some(imu) = port_from_handle(device).and_then(|p| w.physics.sensors.imus.get(&(p as u8)))
    else {
        return;
    };
    let yaw_cw = -(imu.sampled_heading_rad - imu.heading_zero_rad);
    let (a, b, c, d) = rpy_to_quat(imu.roll_rad, imu.pitch_rad, yaw_cw);
    // SAFETY: caller provides a valid pointer to V5_DeviceImuQuaternion.
    unsafe {
        *data = V5_DeviceImuQuaternion { a, b, c, d };
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceImuAttitudeGet(
    device: V5_DeviceT,
    data: *mut V5_DeviceImuAttitude,
) {
    if data.is_null() {
        return;
    }
    let Ok(w) = world().lock() else {
        return;
    };
    let Some(imu) = port_from_handle(device).and_then(|p| w.physics.sensors.imus.get(&(p as u8)))
    else {
        return;
    };
    let rel_ccw = imu.sampled_heading_rad - imu.heading_zero_rad;
    // SAFETY: caller provides a valid pointer to V5_DeviceImuAttitude.
    unsafe {
        *data = V5_DeviceImuAttitude {
            pitch: imu.pitch_rad.to_degrees(),
            roll: imu.roll_rad.to_degrees(),
            yaw: (-rel_ccw.to_degrees()).rem_euclid(360.0),
        };
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceImuRawGyroGet(device: V5_DeviceT, data: *mut V5_DeviceImuRaw) {
    if data.is_null() {
        return;
    }
    let Ok(w) = world().lock() else {
        return;
    };
    let Some(imu) = port_from_handle(device).and_then(|p| w.physics.sensors.imus.get(&(p as u8)))
    else {
        return;
    };
    let [gx, gy, gz] = imu.gyro_dps;
    // SAFETY: caller provides a valid pointer to V5_DeviceImuRaw.
    unsafe {
        *data = V5_DeviceImuRaw {
            x: gx,
            y: gy,
            z: gz,
            w: 0.0,
        };
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceImuRawAccelGet(device: V5_DeviceT, data: *mut V5_DeviceImuRaw) {
    if data.is_null() {
        return;
    }
    let Ok(w) = world().lock() else {
        return;
    };
    let Some(imu) = port_from_handle(device).and_then(|p| w.physics.sensors.imus.get(&(p as u8)))
    else {
        return;
    };
    let [ax, ay, az] = imu.accel_g;
    // SAFETY: caller provides a valid pointer to V5_DeviceImuRaw.
    unsafe {
        *data = V5_DeviceImuRaw {
            x: ax,
            y: ay,
            z: az,
            w: 0.0,
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuStatusGet(device: V5_DeviceT) -> u32 {
    let Ok(w) = world().lock() else {
        return IMU_AUTO_CALIBRATED;
    };
    let Some(imu) = port_from_handle(device).and_then(|p| w.physics.sensors.imus.get(&(p as u8)))
    else {
        return 0;
    };
    if w.elapsed_ms() < imu.calib_until_ms {
        IMU_AUTO_CALIBRATED | IMU_CALIBRATING
    } else {
        IMU_AUTO_CALIBRATED
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuTemperatureGet(_device: V5_DeviceT) -> c_double {
    28.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuModeSet(_device: V5_DeviceT, _mode: u32) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuModeGet(_device: V5_DeviceT) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceImuDataRateSet(_device: V5_DeviceT, _rate: u32) {}
