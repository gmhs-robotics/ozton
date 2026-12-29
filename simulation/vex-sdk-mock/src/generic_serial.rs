//! Smart Port Generic Serial Communication

use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialEnable(_device: V5_DeviceT, _options: i32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialBaudrate(_device: V5_DeviceT, _baudrate: i32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialWriteChar(_device: V5_DeviceT, _c: u8) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialWriteFree(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialTransmit(
    _device: V5_DeviceT,
    _buffer: *const u8,
    _length: i32,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialReadChar(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialPeekChar(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialReceiveAvail(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialReceive(
    _device: V5_DeviceT,
    _buffer: *mut u8,
    _length: i32,
) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialFlush(_device: V5_DeviceT) {}
