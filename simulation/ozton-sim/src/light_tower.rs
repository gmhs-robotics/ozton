//! CTE Workcell Signal Tower

use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerBlinkSet(
    _device: V5_DeviceT,
    _select: u8,
    _mask: u8,
    _onTime: i32,
    _offTime: i32,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerColorSet(_device: V5_DeviceT, _color_id: u32, _value: u32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerRgbGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerRgbSet(_device: V5_DeviceT, _rgb_value: u32, _xyw_value: u32) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerStatusGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerDebugGet(_device: V5_DeviceT, _id: i32) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceLightTowerXywGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
