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
        BrakeMode, BrakeMotors, ChassisCommand, ChassisFault, Drive, DriveConfigError, DriveError,
        Drivetrain, Footprint, HasBraking, LateralDrive, MotorAddress, MotorGroups, SharedMotors,
        UnboundedMotion, WheelActuation, WheelCommand, WheelGearing, WheelSpeedError,
        model::{Differential, Mecanum},
    },
    field::{Boundary, Field, FieldBoundary, MotionMap, Surface, SurfaceMap, Wall, pose_from_wall},
    localization::{
        Localization, LocalizationBuilder, LocalizationError, LocalizationEstimate, VelocityConfig,
    },
    math::geometry::{DVec2, Pose, bearing, direction, wrap_heading},
    motion::{
        AntiTip, ApproachConfig, Arcade, AssistedDriver, Basic, Boomerang, Contact, Curvature,
        DriveAssist, DriveTuning, Handoff, HeadingHold, HeadingLearningConfig, Holonomic,
        Lookahead, LtvLqr, Mirrorable, Motion, MotionConfig, MotionContext, MotionError,
        MotionLimits, MotionOps, MotionStep, MotionTiming, PathConfig, PathGuidance, PurePursuit,
        Ramsete, RateFilters, SeekMotion, SettlingConfig, StepMotion, StepStatus, StoppingConfig,
        Stroke, Tank, TiltAxis, TravelDirection, Wait, prepare_path, settle, try_distance_reset,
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
