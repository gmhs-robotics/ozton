//! V5 Optical Sensor

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_DeviceOpticalGesture, V5_DeviceOpticalRaw, V5_DeviceOpticalRgb};

use crate::sim::{port_from_handle, world};

fn hsv_to_rgb(hue_deg: f64, saturation: f64, brightness: f64) -> (f64, f64, f64) {
    let h = hue_deg.rem_euclid(360.0) / 60.0;
    let s = saturation.clamp(0.0, 1.0);
    let v = brightness.clamp(0.0, 1.0);
    let c = v * s;
    let x = c * (1.0 - ((h % 2.0) - 1.0).abs());
    let m = v - c;
    let (r1, g1, b1) = match h as u32 {
        0 => (c, x, 0.0),
        1 => (x, c, 0.0),
        2 => (0.0, c, x),
        3 => (0.0, x, c),
        4 => (x, 0.0, c),
        _ => (c, 0.0, x),
    };
    (r1 + m, g1 + m, b1 + m)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalHueGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .opticals
                .get(&(port as u8))
                .map(|o| o.hue_deg)
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalSatGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .opticals
                .get(&(port as u8))
                .map(|o| o.saturation)
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalBrightnessGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .opticals
                .get(&(port as u8))
                .map(|o| o.brightness)
        })
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalProximityGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .opticals
                .get(&(port as u8))
                .map(|o| o.proximity.min(255) as i32)
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalRgbGet(device: V5_DeviceT, data: *mut V5_DeviceOpticalRgb) {
    if data.is_null() {
        return;
    }
    let Some(port) = port_from_handle(device) else {
        return;
    };
    let Ok(w) = world().lock() else {
        return;
    };
    let Some(opt) = w.physics.sensors.opticals.get(&(port as u8)) else {
        return;
    };
    let (red, green, blue) = hsv_to_rgb(opt.hue_deg, opt.saturation, opt.brightness);
    // SAFETY: caller provides a valid pointer when non-null.
    unsafe {
        *data = V5_DeviceOpticalRgb {
            red,
            green,
            blue,
            brightness: opt.brightness,
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalLedPwmSet(device: V5_DeviceT, value: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock()
        && let Some(opt) = w.physics.sensors.opticals.get_mut(&(port as u8))
    {
        opt.led_pwm = value.clamp(0, 100);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalLedPwmGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .opticals
                .get(&(port as u8))
                .map(|o| o.led_pwm)
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalStatusGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .map(|w| u32::from(w.physics.sensors.opticals.contains_key(&(port as u8))))
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalRawGet(device: V5_DeviceT, data: *mut V5_DeviceOpticalRaw) {
    if data.is_null() {
        return;
    }
    let Some(port) = port_from_handle(device) else {
        return;
    };
    let Ok(w) = world().lock() else {
        return;
    };
    let Some(opt) = w.physics.sensors.opticals.get(&(port as u8)) else {
        return;
    };
    let (r, g, b) = hsv_to_rgb(opt.hue_deg, opt.saturation, opt.brightness);
    let to_u16 = |v: f64| (v.clamp(0.0, 1.0) * f64::from(u16::MAX)).round() as u16;
    // SAFETY: caller provides a valid pointer when non-null.
    unsafe {
        *data = V5_DeviceOpticalRaw {
            clear: to_u16(opt.brightness),
            red: to_u16(r),
            green: to_u16(g),
            blue: to_u16(b),
        };
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalModeSet(device: V5_DeviceT, mode: u32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.optical_cfg.entry(port as u8).or_default().mode = mode;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalModeGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.optical_cfg.get(&(port as u8)).map(|c| c.mode))
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalGestureGet(
    _device: V5_DeviceT,
    pData: *mut V5_DeviceOpticalGesture,
) -> u32 {
    if !pData.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *pData = V5_DeviceOpticalGesture::default();
        }
    }
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalGestureEnable(device: V5_DeviceT) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.optical_cfg.entry(port as u8).or_default().gesture_enabled = true;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalGestureDisable(device: V5_DeviceT) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.optical_cfg.entry(port as u8).or_default().gesture_enabled = false;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalProximityThreshold(device: V5_DeviceT, value: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.optical_cfg
            .entry(port as u8)
            .or_default()
            .proximity_threshold = value;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalIntegrationTimeSet(device: V5_DeviceT, timeMs: c_double) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.optical_cfg
            .entry(port as u8)
            .or_default()
            .integration_time_ms = timeMs.clamp(3.0, 712.0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalIntegrationTimeGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 103.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.optical_cfg
                .get(&(port as u8))
                .map(|c| c.integration_time_ms)
        })
        .unwrap_or(103.0)
}
