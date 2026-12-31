//! The firmware and application share a single, additive Cargo feature selection.

/// Whether a diagnostic kind is enabled in this build, independent of sink availability.
///
/// Use `if const { channel_enabled("ROBOT_POSE") }` around expensive sample preparation.
/// Literal kinds in `log_row!` and `log_fields!` already guard their arguments.
/// The stream context, build, competition status and gap records accompany any recording.
/// Fault and warning messages are retained separately from ordinary `EVENT` messages.
#[inline(always)]
pub const fn channel_enabled(kind: &str) -> bool {
    if !cfg!(feature = "logging") {
        return false;
    }
    match kind.as_bytes() {
        b"BUILD"
        | b"STREAM_SOURCE"
        | b"STREAM_CONTEXT"
        | b"COMPETITION_STATUS"
        | b"ROUTE_START"
        | b"ROUTE_END"
        | b"TELEMETRY_GAP" => true,
        b"ROBOT_POSE" => cfg!(feature = "log-robot-pose"),
        // Field playback needs the surveyed start to interpret a pose in world coordinates.
        b"LOCALIZATION_REGISTER" => cfg!(any(
            feature = "log-robot-pose",
            feature = "log-localization"
        )),
        b"MCL_PARTICLES" => cfg!(feature = "log-mcl-particles"),
        b"MCL" | b"MCL_BEAMS" => cfg!(feature = "log-mcl"),
        b"DISTANCE" | b"DISTANCE_PACKET" | b"LOCALIZATION_RANGE" | b"DSR" => {
            cfg!(feature = "log-ranges")
        }
        b"LOCALIZATION"
        | b"LOCALIZATION_ESTIMATOR"
        | b"LOCALIZATION_POSE"
        | b"VELOCITY_UNCERTAINTY" => cfg!(feature = "log-localization"),
        b"TRACKING_INPUT" | b"TRACKING_UPDATE" | b"TRACKING_WHEEL" | b"TRACK" | b"DRIVE"
        | b"IMU" | b"ROTATION" => cfg!(feature = "log-tracking"),
        b"SHAFTS" => cfg!(any(feature = "log-motors", feature = "log-tracking")),
        b"MOTOR" => cfg!(feature = "log-motors"),
        b"JOINT_POSITION" => cfg!(feature = "log-joints"),
        b"MOTION_COMMAND" | b"MOTION_GUIDANCE" | b"MOTION_PID" | b"MOTION_STEP"
        | b"MOTION_TARGET" | b"COAST_RELEASE" => cfg!(feature = "log-motion"),
        b"PATH_END" | b"PATH_PLAN" | b"PATH_RESULT" | b"PATH_SAMPLE" | b"PATH_TICK"
        | b"PATH_TIMING" => cfg!(feature = "log-path"),
        b"BATTERY" | b"SMART_PORT" | b"HARDWARE_SKIPPED" | b"SD_QUEUE" => {
            cfg!(feature = "log-hardware")
        }
        b"PROFILE" => cfg!(feature = "log-profile"),
        b"EVENT" => cfg!(feature = "log-events"),
        _ => cfg!(feature = "log-custom"),
    }
}
