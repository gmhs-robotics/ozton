//! V5 Smart Motor

use core::ffi::c_double;

use ozton_simulator::motor::{MotorBrakeMode, MotorControlMode, MotorGearset, MotorState};
use vex_sdk::V5_DeviceT;
pub use vex_sdk::{
    V5_DeviceMotorPid, V5MotorBrakeMode, V5MotorControlMode, V5MotorEncoderUnits, V5MotorGearset,
};

use crate::sim::{port_from_handle, world};

mod conversion;
use conversion::{
    from_core_brake, from_core_gearset, from_core_mode, rev_to_units, to_core_brake,
    to_core_gearset, to_core_mode, units_to_rev,
};
mod configuration;
mod position;
mod power;
mod status;
mod velocity;
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorPositionPidSet(_device: V5_DeviceT, _pid: *mut V5_DeviceMotorPid) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorVelocityPidSet(_device: V5_DeviceT, _pid: *mut V5_DeviceMotorPid) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceMotorExternalProfileSet(
    _device: V5_DeviceT,
    _position: c_double,
    _velocity: i32,
) {
}

pub use configuration::*;
pub use position::*;
pub use power::*;
pub use status::*;
pub use velocity::*;
