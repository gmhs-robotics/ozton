//! V5 Smart Radio

use core::ffi::{c_char, c_int};

use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericRadioConnection(
    _device: V5_DeviceT,
    _link_id: *mut c_char,
    _type: c_int,
    _ov: bool,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericRadioWriteFree(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericRadioTransmit(
    _device: V5_DeviceT,
    _data: *const u8,
    _size: u16,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericRadioReceiveAvail(_device: V5_DeviceT) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericRadioReceive(
    _device: V5_DeviceT,
    _data: *mut u8,
    _size: u16,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericRadioLinkStatus(_device: V5_DeviceT) -> bool {
    Default::default()
}
