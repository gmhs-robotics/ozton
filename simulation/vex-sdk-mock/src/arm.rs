//! CTE Workcell Arm

use core::ffi::c_double;

pub use vex_sdk::V5_DeviceArmTipPosition;
use vex_sdk::V5_DeviceT;

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmMoveTipCommandLinearAdv(
    _device: V5_DeviceT,
    _position: *mut V5_DeviceArmTipPosition,
    _j6_rotation: c_double,
    _j6_velocity: u16,
    _relative: bool,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmMoveTipCommandJointAdv(
    _device: V5_DeviceT,
    _position: *mut V5_DeviceArmTipPosition,
    _j6_rotation: c_double,
    _j6_velocity: u16,
    _relative: bool,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmTipPositionGetAdv(
    _device: V5_DeviceT,
    _position: *mut V5_DeviceArmTipPosition,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmPoseSet(_device: V5_DeviceT, _pose: u8, _velocity: u16) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmMoveTipCommandLinear(
    _device: V5_DeviceT,
    _x: i32,
    _y: i32,
    _z: i32,
    _pose: u8,
    _velocity: u16,
    _rotation: c_double,
    _rot_velocity: u16,
    _relative: bool,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmMoveTipCommandJoint(
    _device: V5_DeviceT,
    _x: i32,
    _y: i32,
    _z: i32,
    _pose: u8,
    _velocity: u16,
    _rotation: c_double,
    _rot_velocity: u16,
    _relative: bool,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmMoveJointsCommand(
    _device: V5_DeviceT,
    _positions: *mut c_double,
    _velocities: *mut u16,
    _j6_rotation: c_double,
    _j6_velocity: u16,
    _j7_volts: c_double,
    _j7_timeout: u16,
    _j7_i_limit: u16,
    _relative: bool,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmSpinJoints(_device: V5_DeviceT, _velocities: *mut c_double) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmSetJointPositions(
    _device: V5_DeviceT,
    _new_positions: *mut c_double,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmPickUpCommand(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmDropCommand(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmMoveVoltsCommand(_device: V5_DeviceT, _voltages: *mut c_double) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmFullStop(_device: V5_DeviceT, _brakeMode: u8) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmEnableProfiler(_device: V5_DeviceT, _enable: u8) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmProfilerVelocitySet(
    _device: V5_DeviceT,
    _linear_velocity: u16,
    _joint_velocity: u16,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmSaveZeroValues(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmForceZeroCommand(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmClearZeroValues(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmBootload(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmTipPositionGet(
    _device: V5_DeviceT,
    _x: *mut i32,
    _y: *mut i32,
    _z: *mut i32,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmJointInfoGet(
    _device: V5_DeviceT,
    _positions: *mut c_double,
    _velocities: *mut c_double,
    _currents: *mut i32,
) {
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmJ6PositionGet(_device: V5_DeviceT) -> c_double {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmBatteryGet(_device: V5_DeviceT) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmServoFlagsGet(_device: V5_DeviceT, _servoID: u32) -> i32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmStatusGet(_device: V5_DeviceT) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmDebugGet(_device: V5_DeviceT, _id: i32) -> u32 {
    Default::default()
}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmJointErrorsGet(_device: V5_DeviceT, _errors: *mut u8) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmJ6PositionSet(_device: V5_DeviceT, _position: i16) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmStopJointsCommand(_device: V5_DeviceT, _brakeModes: *mut i16) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmReboot(_device: V5_DeviceT) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceArmTipOffsetSet(_device: V5_DeviceT, _x: i32, _y: i32, _z: i32) {}
