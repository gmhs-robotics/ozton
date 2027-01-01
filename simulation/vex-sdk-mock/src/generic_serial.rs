//! Smart Port Generic Serial Communication

use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericSerialEnable(device: V5_DeviceT, _options: i32) {
    // SerialPort::open waits for VEXos to report the new port mode.
    if let Some(port) = crate::sim::port_from_handle(device)
        && let Ok(mut world) = crate::sim::world().lock()
        && world.port_device_type(port) == vex_sdk::V5_DeviceType::kDeviceTypeNoSensor
    {
        world.serial_ports[port - 1] = true;
    }
}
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
