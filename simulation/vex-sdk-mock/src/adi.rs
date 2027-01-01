//! ADI Devices

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_AdiPortConfiguration, V5_DeviceBumperState};

use crate::sim::{INTERNAL_ADI_PORT, world};

fn with_port<T>(
    device: V5_DeviceT,
    port: u32,
    apply: impl FnOnce(&mut ozton_simulator::physics::AdiPortState) -> T,
) -> Option<T> {
    let mut world = world().lock().ok()?;
    let bank = match device as usize {
        INTERNAL_ADI_PORT => &mut world.physics.adi,
        number => world.adi_expanders.get_mut(&number)?,
    };
    bank.get_mut(port as usize).map(apply)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiPortConfigSet(
    device: V5_DeviceT,
    port: u32,
    config: V5_AdiPortConfiguration,
) {
    with_port(device, port, |state| state.config = u32::from(config.0));
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiPortConfigGet(
    device: V5_DeviceT,
    port: u32,
) -> V5_AdiPortConfiguration {
    with_port(device, port, |state| {
        V5_AdiPortConfiguration(state.config as u8)
    })
    .unwrap_or(V5_AdiPortConfiguration::kAdiPortTypeUndefined)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiValueSet(device: V5_DeviceT, port: u32, value: i32) {
    with_port(device, port, |state| state.value = value);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAdiValueGet(device: V5_DeviceT, port: u32) -> i32 {
    with_port(device, port, |state| state.value).unwrap_or(0)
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
