//! Ozton's programmed competition framework.

#![cfg_attr(docsrs, feature(doc_cfg))]

pub use ozton_diagnostics as diagnostics;
pub use ozton_drivetrain as drivetrain;
pub use ozton_game as field;
pub use ozton_game as game;
pub use ozton_game::{Alliance, FieldTransform, Perimeter, Setup, Side};
pub use ozton_localization as localization;
pub use ozton_macros::main;
pub use ozton_math as math;
pub use ozton_math::{
    control, control::Direction, position_xy, position_xyh, position_xyz, position_xyzh, qty,
    units, uom,
};
pub use ozton_motion as motion;
pub use ozton_runtime as runtime;
pub use ozton_runtime::{run, run_with_metadata};
pub use ozton_tracking::{self as tracking, Mounted, shared_motors};
pub use ozton_ui as ui;
pub use vexide;

/// Common errors for robot route callbacks.
pub mod autonomous {
    pub use ozton_runtime::control_error::{ControlError, ControlResult};
}
pub mod calibration;
pub mod prelude {
    //! Common imports for wiring, driving, and programming a robot with Ozton.

    #[cfg(feature = "override")]
    pub use crate::field::override_game::{
        Goal, GoalId, GoalKind, LoaderId, OverrideField, StackId, ToggleId,
    };
    #[cfg(not(target_os = "vexos"))]
    pub use crate::math::path::{PathBuilder, Waypoint};
    pub use crate::{
        Alliance, FieldTransform, Mounted, Perimeter, Setup, Side,
        autonomous::{ControlError, ControlResult},
        control::{Pid, button_edge, deadzone},
        drivetrain::{
            BrakeMode, BrakeMotors, ChassisCommand, ChassisFault, Drive, DriveConfigError,
            DriveError, Drivetrain, Footprint, HasBraking, LateralDrive, MotorAddress, MotorGroups,
            OffsetDrivetrain, SharedMotors, UnboundedMotion, WheelActuation, WheelCommand,
            WheelGearing, WheelSpeedError, chassis_footprint,
            model::{Differential, Mecanum},
        },
        field::{
            Boundary, Field, FieldBoundary, MotionMap, Surface, SurfaceMap, Wall, pose_from_wall,
        },
        localization::{
            Localization, LocalizationBuilder, LocalizationError, LocalizationEstimate,
            VelocityConfig,
        },
        math::geometry::{DVec2, Pose, bearing, direction, wrap_heading},
        motion::{
            AntiTip, ApproachConfig, Arcade, ArcadeInput, AssistSet, Basic, Boomerang, Contact,
            ControllerMotion, Curvature, CurvatureInput, Decision, Demand, DriveTuning,
            FieldCentric, Handoff, HeadingHold, HeadingLearningConfig, Holonomic, HolonomicInput,
            Limits, Lookahead, LtvLqr, Mirrorable, Motion, MotionAssist, MotionConfig,
            MotionContext, MotionController, MotionError, MotionLimits, MotionOps, MotionTiming,
            PathConfig, PathGuidance, PurePursuit, Ramsete, RateFilters, SeekMotion,
            SettlingConfig, StaticPath, Stop, StoppingConfig, Stroke, Tank, TankInput, Tick,
            TiltAxis, TravelDirection, Wait, prepare_path, settle, try_distance_reset,
        },
        position_xy, position_xyh, position_xyz, position_xyzh, qty, run, run_with_metadata,
        runtime::{InitResult, MotorHealth, MotorWarning, Route, RunContext, Runtime},
        shared_motors,
        tracking::{
            NoTracking, ProvidesDriveEncoders, ProvidesHeading, ProvidesRanges, ProvidesTilt,
            ReadHeading, ReadTilt, Tracking, TrackingError, TrackingSource,
            inertial::InertialSensorTracking,
            mount::MountFrame,
            odometric::{
                DifferentialTracking,
                wheel::{MountedWheel, TrackingWheel},
            },
            range::{DistanceTracker, RangeRoles},
        },
        ui::Ui,
    };
}

/// Application provenance from the standard Ozton host build helper.
/// Environment expressions expand in the application, not the library.
#[doc(hidden)]
#[macro_export]
macro_rules! build_metadata {
    () => {
        $crate::runtime::BuildMetadata {
            application: env!("CARGO_PKG_NAME"),
            version: env!("CARGO_PKG_VERSION"),
            source: $crate::runtime::SourceRevision {
                commit: match option_env!("OZTON_APP_COMMIT") {
                    Some(value) => value,
                    None => "unknown",
                },
                tree: match option_env!("OZTON_APP_TREE") {
                    Some(value) => value,
                    None => "unknown",
                },
            },
            ozton: $crate::runtime::SourceRevision {
                commit: match option_env!("OZTON_COMMIT") {
                    Some(value) => value,
                    None => "unknown",
                },
                tree: match option_env!("OZTON_TREE") {
                    Some(value) => value,
                    None => "unknown",
                },
            },
            compiler: match option_env!("OZTON_APP_BUILD_COMPILER") {
                Some(value) => value,
                None => "unknown",
            },
            target: match option_env!("OZTON_APP_BUILD_TARGET") {
                Some(value) => value,
                None => "unknown",
            },
            profile: match option_env!("OZTON_APP_BUILD_PROFILE") {
                Some(value) => value,
                None => "unknown",
            },
            configuration: "route-selected",
        }
    };
}
