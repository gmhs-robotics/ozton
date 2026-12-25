//! V5 Workcell Electromagnet

use core::ffi::c_double;

pub use vex_sdk::V5_DeviceMagnetDuration;
use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetPowerSet(_device: V5_DeviceT, _value: i32, _time: i32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetPowerGet(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetPickup(_device: V5_DeviceT, _duration: V5_DeviceMagnetDuration) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetDrop(_device: V5_DeviceT, _duration: V5_DeviceMagnetDuration) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetTemperatureGet(_device: V5_DeviceT) -> c_double {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetCurrentGet(_device: V5_DeviceT) -> c_double {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMagnetStatusGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
