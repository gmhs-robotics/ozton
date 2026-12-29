//! V5 Vision Sensor

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{
    V5_DeviceVisionObject, V5_DeviceVisionRgb, V5_DeviceVisionSignature, V5VisionLedMode,
    V5VisionMode, V5VisionWBMode, V5VisionWifiMode,
};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionModeSet(_device: V5_DeviceT, _mode: V5VisionMode) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionModeGet(_device: V5_DeviceT) -> V5VisionMode {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionObjectCountGet(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionObjectGet(
    _device: V5_DeviceT,
    _index: u32,
    _object: *mut V5_DeviceVisionObject,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionSignatureSet(
    _device: V5_DeviceT,
    _signature: *mut V5_DeviceVisionSignature,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionSignatureGet(
    _device: V5_DeviceT,
    _id: u32,
    _signature: *mut V5_DeviceVisionSignature,
) -> bool {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionBrightnessSet(_device: V5_DeviceT, _percent: u8) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionBrightnessGet(_device: V5_DeviceT) -> u8 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionWhiteBalanceModeSet(_device: V5_DeviceT, _mode: V5VisionWBMode) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionWhiteBalanceModeGet(_device: V5_DeviceT) -> V5VisionWBMode {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionWhiteBalanceSet(_device: V5_DeviceT, _color: V5_DeviceVisionRgb) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionWhiteBalanceGet(_device: V5_DeviceT) -> V5_DeviceVisionRgb {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionLedModeSet(_device: V5_DeviceT, _mode: V5VisionLedMode) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionLedModeGet(_device: V5_DeviceT) -> V5VisionLedMode {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionLedBrigntnessSet(_device: V5_DeviceT, _percent: u8) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionLedBrigntnessGet(_device: V5_DeviceT) -> u8 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionLedColorSet(_device: V5_DeviceT, _color: V5_DeviceVisionRgb) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionLedColorGet(_device: V5_DeviceT) -> V5_DeviceVisionRgb {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionWifiModeSet(_device: V5_DeviceT, _mode: V5VisionWifiMode) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceVisionWifiModeGet(_device: V5_DeviceT) -> V5VisionWifiMode {
    Default::default()
}
