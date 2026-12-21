//! V5 GPS

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_DeviceGpsAttitude, V5_DeviceGpsQuaternion, V5_DeviceGpsRaw};

use crate::sim::{port_from_handle, world};

fn rpy_to_quat(roll: f64, pitch: f64, yaw: f64) -> (f64, f64, f64, f64) {
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();
    let x = sr * cp * cy - cr * sp * sy;
    let y = cr * sp * cy + sr * cp * sy;
    let z = cr * cp * sy - sr * sp * cy;
    let w = cr * cp * cy + sr * sp * sy;
    (x, y, z, w)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsReset(device: V5_DeviceT) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.gps_cfg.entry(port as u8).or_default().rotation_offset_deg = 0.0;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsHeadingGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    let Ok(w) = world().lock() else {
        return 0.0;
    };
    let port_u8 = port as u8;
    let offset = w
        .gps_cfg
        .get(&port_u8)
        .map_or(0.0, |c| c.rotation_offset_deg);
    if let Some(gps) = w.physics.sensors.gps.get(&port_u8) {
        gps.heading_deg + offset
    } else {
        (-w.physics.chassis.heading_rad.to_degrees()) + offset
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsDegreesGet(device: V5_DeviceT) -> c_double {
    vexDeviceGpsHeadingGet(device).rem_euclid(360.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsQuaternionGet(
    device: V5_DeviceT,
    data: *mut V5_DeviceGpsQuaternion,
) {
    if data.is_null() {
        return;
    }
    let Some(port) = port_from_handle(device) else {
        return;
    };
    let Ok(w) = world().lock() else {
        return;
    };
    let port_u8 = port as u8;
    let offset = w
        .gps_cfg
        .get(&port_u8)
        .map_or(0.0, |c| c.rotation_offset_deg);
    let heading_deg = w
        .physics
        .sensors
        .gps
        .get(&port_u8)
        .map(|g| g.heading_deg + offset)
        .unwrap_or_else(|| (-w.physics.chassis.heading_rad.to_degrees()) + offset);
    let c = &w.physics.chassis;
    let (x, y, z, qw) = rpy_to_quat(c.roll_rad, c.pitch_rad, heading_deg.to_radians());
    // SAFETY: caller provides a valid pointer when non-null.
    unsafe {
        *data = V5_DeviceGpsQuaternion { x, y, z, w: qw };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsAttitudeGet(
    device: V5_DeviceT,
    data: *mut V5_DeviceGpsAttitude,
    _bRaw: bool,
) {
    if data.is_null() {
        return;
    }
    let Some(port) = port_from_handle(device) else {
        return;
    };
    let Ok(w) = world().lock() else {
        return;
    };
    let port_u8 = port as u8;
    let offset = w
        .gps_cfg
        .get(&port_u8)
        .map_or(0.0, |c| c.rotation_offset_deg);
    let c = &w.physics.chassis;
    let (pos_x, pos_y, heading_deg) = if let Some(gps) = w.physics.sensors.gps.get(&port_u8) {
        (gps.x_m, gps.y_m, (gps.heading_deg + offset).rem_euclid(360.0))
    } else {
        (
            c.x_m,
            c.y_m,
            (-c.heading_rad.to_degrees() + offset).rem_euclid(360.0),
        )
    };
    // SAFETY: caller provides a valid pointer when non-null.
    unsafe {
        *data = V5_DeviceGpsAttitude {
            pitch: c.pitch_rad.to_degrees(),
            roll: c.roll_rad.to_degrees(),
            yaw: heading_deg,
            position_x: pos_x,
            position_y: pos_y,
            position_z: c.z_m,
            az: 0.0,
            el: 0.0,
            rot: heading_deg,
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsRawGyroGet(_device: V5_DeviceT, data: *mut V5_DeviceGpsRaw) {
    if data.is_null() {
        return;
    }
    let Ok(w) = world().lock() else {
        return;
    };
    let [gx, gy, gz] = w
        .physics
        .sensors
        .imu
        .map(|imu| imu.gyro_dps)
        .unwrap_or([0.0, 0.0, w.physics.chassis.omega_radps.to_degrees()]);
    // SAFETY: caller provides a valid pointer when non-null.
    unsafe {
        *data = V5_DeviceGpsRaw {
            x: gx,
            y: gy,
            z: gz,
            w: 0.0,
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsRawAccelGet(_device: V5_DeviceT, data: *mut V5_DeviceGpsRaw) {
    if data.is_null() {
        return;
    }
    let Ok(w) = world().lock() else {
        return;
    };
    let [ax, ay, az] = w
        .physics
        .sensors
        .imu
        .map(|imu| imu.accel_g)
        .unwrap_or([0.0, 0.0, 1.0]);
    // SAFETY: caller provides a valid pointer when non-null.
    unsafe {
        *data = V5_DeviceGpsRaw {
            x: ax,
            y: ay,
            z: az,
            w: 0.0,
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsStatusGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.physics.sensors.gps.get(&(port as u8)).map(|g| g.status))
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsModeSet(device: V5_DeviceT, mode: u32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.gps_cfg.entry(port as u8).or_default().mode = mode;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsModeGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.gps_cfg.get(&(port as u8)).map(|c| c.mode))
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsDataRateSet(_device: V5_DeviceT, _rate: u32) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsOriginSet(device: V5_DeviceT, ox: c_double, oy: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        let cfg = w.gps_cfg.entry(port as u8).or_default();
        cfg.origin_x = ox;
        cfg.origin_y = oy;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsOriginGet(
    device: V5_DeviceT,
    ox: *mut c_double,
    oy: *mut c_double,
) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    let Ok(w) = world().lock() else {
        return;
    };
    let cfg = w.gps_cfg.get(&(port as u8)).copied().unwrap_or_default();
    if !ox.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *ox = cfg.origin_x;
        }
    }
    if !oy.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *oy = cfg.origin_y;
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsRotationSet(device: V5_DeviceT, value: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.gps_cfg.entry(port as u8).or_default().rotation_offset_deg = value;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsRotationGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.gps_cfg.get(&(port as u8)).map(|c| c.rotation_offset_deg))
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsInitialPositionSet(
    _device: V5_DeviceT,
    _initial_x: c_double,
    _initial_y: c_double,
    _initial_rotation: c_double,
) {
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsErrorGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .gps
                .get(&(port as u8))
                .map(|_| 0.005)
        })
        .unwrap_or(0.0)
}
