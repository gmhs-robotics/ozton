#![deny(unsafe_op_in_unsafe_fn)]
#![allow(non_camel_case_types)]
#![allow(non_upper_case_globals)]
#![allow(non_snake_case)]

pub mod sim;

pub mod abs_enc;
pub mod adi;
pub mod ai_vision;
pub mod arm;
pub mod battery {
    //! V5 Smart Battery (backed by `ozton-simulator`'s real LiFePO4 voltage, discharge, thermal & brownout model).

    use core::ffi::c_double;

    use crate::sim::world;

    #[unsafe(no_mangle)]
    pub extern "C" fn vexBatteryVoltageGet() -> i32 {
        world()
            .lock()
            .map(|w| (w.physics.battery.terminal_v * 1000.0).round() as i32)
            .unwrap_or(12800)
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexBatteryCurrentGet() -> i32 {
        world()
            .lock()
            .map(|w| (w.physics.battery.current_a * 1000.0).round() as i32)
            .unwrap_or(450)
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexBatteryTemperatureGet() -> c_double {
        world()
            .lock()
            .map(|w| w.physics.battery.temperature_c)
            .unwrap_or(24.0)
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexBatteryCapacityGet() -> c_double {
        world()
            .lock()
            .map(|w| w.physics.battery.capacity_pct())
            .unwrap_or(100.0)
    }
}
pub mod competition {
    //! Competition Control

    use crate::sim::world;

    #[unsafe(no_mangle)]
    pub extern "C" fn vexCompetitionStatus() -> u32 {
        world()
            .lock()
            .map(|w| w.physics.competition().flags)
            .unwrap_or(ozton_simulator::protocol::COMP_DISABLED)
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexCompetitionControl(data: u32) {
        if let Ok(mut w) = world().lock() {
            w.switch(data);
        }
    }
}
pub mod controller;
pub mod device;
pub mod display;
pub mod distance;
pub mod file;
pub mod generic_radio {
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
}
pub mod generic_serial {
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
}
pub mod gps;
pub mod imu;
pub mod led {
    //! V5 LED
    //!
    //! This device is not sold by VEX and only exists as development hardware.

    pub use vex_sdk::V5_DeviceLedColor;
    use vex_sdk::V5_DeviceT;

    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceLedSet(_device: V5_DeviceT, _value: V5_DeviceLedColor) {}
    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceLedRgbSet(_device: V5_DeviceT, _color: u32) {}
    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceLedGet(_device: V5_DeviceT) -> V5_DeviceLedColor {
        Default::default()
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceLedRgbGet(_device: V5_DeviceT) -> u32 {
        Default::default()
    }
}
pub mod light_tower {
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
    pub extern "C" fn vexDeviceLightTowerColorSet(
        _device: V5_DeviceT,
        _color_id: u32,
        _value: u32,
    ) {
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceLightTowerRgbGet(_device: V5_DeviceT) -> u32 {
        Default::default()
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceLightTowerRgbSet(
        _device: V5_DeviceT,
        _rgb_value: u32,
        _xyw_value: u32,
    ) {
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
}
pub mod magnet {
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
    pub extern "C" fn vexDeviceMagnetPickup(
        _device: V5_DeviceT,
        _duration: V5_DeviceMagnetDuration,
    ) {
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceMagnetDrop(_device: V5_DeviceT, _duration: V5_DeviceMagnetDuration) {
    }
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
}
pub mod motor;
pub mod optical;
pub mod pneumatic;
pub mod range {
    //! Rangefinder/Lidar Sensor
    //!
    //! This sensor is not sold by VEX.

    use vex_sdk::V5_DeviceT;

    #[unsafe(no_mangle)]
    pub extern "C" fn vexDeviceRangeValueGet(_device: V5_DeviceT) -> i32 {
        Default::default()
    }
}
pub mod serial {
    //! USB Serial Communication -> IPC bridge to Ozton Hub.

    use crate::sim::world;

    #[unsafe(no_mangle)]
    pub extern "C" fn vexSerialWriteChar(channel: u32, c: u8) -> i32 {
        if channel == 1
            && let Ok(mut w) = world().lock()
        {
            w.ipc.push_serial_byte(c);
        }
        1
    }

    /// # Safety
    ///
    /// - `data` must be a valid pointer to a buffer of length `data_len`.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn vexSerialWriteBuffer(
        channel: u32,
        data: *const u8,
        data_len: u32,
    ) -> i32 {
        if data.is_null() || data_len == 0 {
            return 0;
        }
        // SAFETY: caller guarantees `data` is valid for `data_len` bytes.
        let slice = unsafe { core::slice::from_raw_parts(data, data_len as usize) };
        if channel == 1
            && let Ok(mut w) = world().lock()
        {
            w.ipc.push_serial_slice(slice);
            w.ipc.flush_serial();
        }
        data_len as i32
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexSerialReadChar(channel: u32) -> i32 {
        if channel == 1
            && let Ok(mut world) = world().lock()
        {
            return world.ipc.usb_input.pop_front().map_or(-1, i32::from);
        }
        -1
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexSerialPeekChar(channel: u32) -> i32 {
        if channel == 1
            && let Ok(world) = world().lock()
        {
            return world.ipc.usb_input.front().copied().map_or(-1, i32::from);
        }
        -1
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn vexSerialWriteFree(_channel: u32) -> i32 {
        4096
    }
}
pub mod system;
pub mod task;
pub mod touch {
    //! Brain Screen Touchscreen -> virtual RouteMenu tap delivery.

    pub use vex_sdk::{V5_TouchEvent, V5_TouchStatus};

    use crate::sim::world;

    #[unsafe(no_mangle)]
    pub extern "C" fn vexTouchUserCallbackSet(
        _callback: unsafe extern "C" fn(V5_TouchEvent, i32, i32),
    ) {
    }

    /// # Safety
    /// Each non-null output must be aligned and writable for one value of its pointee type.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn vexTouchDataGet(status: *mut V5_TouchStatus) {
        if status.is_null() {
            return;
        }
        if let Ok(w) = world().lock() {
            // SAFETY: caller provides a valid pointer when non-null.
            unsafe {
                *status = w.touch_status;
            }
        }
    }
}
pub mod vision;

pub use abs_enc::*;
pub use adi::*;
pub use ai_vision::*;
pub use arm::*;
pub use battery::*;
pub use competition::*;
pub use controller::*;
pub use device::*;
pub use display::*;
pub use distance::*;
pub use file::*;
pub use generic_radio::*;
pub use generic_serial::*;
pub use gps::*;
pub use imu::*;
pub use led::*;
pub use light_tower::*;
pub use magnet::*;
pub use motor::*;
pub use optical::*;
pub use pneumatic::*;
pub use range::*;
pub use serial::*;
pub use system::*;
pub use task::*;
pub use touch::*;
pub use vision::*;
