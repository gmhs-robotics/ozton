//! Schema-specific telemetry follows the same selection as generic rows.

use std::time::Duration;

use super::publish;
use crate::serial::Frame;

/// Record the robot's pose from one estimator update.
#[inline]
pub fn robot_pose(frame: Frame, pose: ozton_log::RobotPose, registered: bool, trusted: bool) {
    if !const { crate::channel_enabled("ROBOT_POSE") } {
        return;
    }
    use ozton_log::Value;
    static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
    if let Ok(mut packet) = FRAME.try_lock()
        && pose
            .encode(
                &mut packet,
                frame.time,
                [
                    ("seq", Value::Unsigned(frame.sequence)),
                    ("registered", Value::Bool(registered)),
                    ("trusted", Value::Bool(trusted)),
                ],
            )
            .is_ok()
    {
        publish(&packet, "ROBOT_POSE", false);
    }
}

/// Publish a measured mechanism coordinate to the same sinks as robot pose.
#[inline]
pub fn joint_position(time: Duration, joint: ozton_log::JointPosition<'_>) {
    if !const { crate::channel_enabled("JOINT_POSITION") } {
        return;
    }
    static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
    if let Ok(mut packet) = FRAME.try_lock()
        && joint.encode(&mut packet, time).is_ok()
    {
        publish(&packet, "JOINT_POSITION", false);
    }
}
