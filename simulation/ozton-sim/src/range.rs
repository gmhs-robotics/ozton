//! Rangefinder/Lidar Sensor
//!
//! This sensor is not sold by VEX.

use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceRangeValueGet(_device: V5_DeviceT) -> i32 {
    Default::default()
}
