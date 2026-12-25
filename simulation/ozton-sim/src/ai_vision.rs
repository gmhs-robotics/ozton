//! V5 AI Vision Sensor

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_DeviceAiVisionCode, V5_DeviceAiVisionColor, V5_DeviceAiVisionObject};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionClassNameGet(
    _device: V5_DeviceT,
    _id: i32,
    _pName: *mut u8,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionCodeGet(
    _device: V5_DeviceT,
    _id: u32,
    _pCode: *mut V5_DeviceAiVisionCode,
) -> bool {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionCodeSet(
    _device: V5_DeviceT,
    _pCode: *mut V5_DeviceAiVisionCode,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionColorGet(
    _device: V5_DeviceT,
    _id: u32,
    _pColor: *mut V5_DeviceAiVisionColor,
) -> bool {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionColorSet(
    _device: V5_DeviceT,
    _pColor: *mut V5_DeviceAiVisionColor,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionModeGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionModeSet(_device: V5_DeviceT, _mode: u32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionObjectCountGet(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionObjectGet(
    _device: V5_DeviceT,
    _indexObj: u32,
    _pObject: *mut V5_DeviceAiVisionObject,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionSensorSet(
    _device: V5_DeviceT,
    _brightness: c_double,
    _contrast: c_double,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionStatusGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAiVisionTemperatureGet(_device: V5_DeviceT) -> c_double {
    Default::default()
}
