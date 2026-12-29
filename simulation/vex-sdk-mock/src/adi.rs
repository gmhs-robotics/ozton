//! ADI Devices

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_AdiPortConfiguration, V5_DeviceBumperState};

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiPortConfigSet(
    _device: V5_DeviceT,
    port: u32,
    config: V5_AdiPortConfiguration,
) {
    let idx = port as usize;
    if idx < 8
        && let Ok(mut w) = world().lock()
    {
        w.physics.adi[idx].config = u32::from(config.0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiPortConfigGet(
    _device: V5_DeviceT,
    port: u32,
) -> V5_AdiPortConfiguration {
    let idx = port as usize;
    if idx >= 8 {
        return V5_AdiPortConfiguration::kAdiPortTypeUndefined;
    }
    world()
        .lock()
        .map(|w| V5_AdiPortConfiguration(w.physics.adi[idx].config as u8))
        .unwrap_or(V5_AdiPortConfiguration::kAdiPortTypeUndefined)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiValueSet(_device: V5_DeviceT, port: u32, value: i32) {
    if port < 8
        && let Ok(mut w) = world().lock()
    {
        w.physics.set_adi_value((port + 1) as u8, value);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiValueGet(_device: V5_DeviceT, port: u32) -> i32 {
    let idx = port as usize;
    if idx >= 8 {
        return 0;
    }
    world()
        .lock()
        .map(|w| w.physics.adi[idx].value)
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiAddrLedSet(
    _device: V5_DeviceT,
    _port: u32,
    _pData: *mut u32,
    _nOffset: u32,
    _nLength: u32,
    _options: u32,
) {
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceBumperGet(_device: V5_DeviceT) -> V5_DeviceBumperState {
    let Ok(w) = world().lock() else {
        return V5_DeviceBumperState::kBumperReleased;
    };
    let pressed = w.physics.adi.iter().any(|p| {
        let cfg = V5_AdiPortConfiguration(p.config as u8);
        matches!(
            cfg,
            V5_AdiPortConfiguration::kAdiPortTypeLegacyButton
                | V5_AdiPortConfiguration::kAdiPortTypeSmartButton
                | V5_AdiPortConfiguration::kAdiPortTypeDigitalIn
        ) && p.value != 0
    });
    if pressed {
        V5_DeviceBumperState::kBumperPressed
    } else {
        V5_DeviceBumperState::kBumperReleased
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGyroReset(_device: V5_DeviceT) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGyroHeadingGet(_device: V5_DeviceT) -> c_double {
    Default::default()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGyroDegreesGet(_device: V5_DeviceT) -> c_double {
    Default::default()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceSonarValueGet(_device: V5_DeviceT) -> i32 {
    Default::default()
}
