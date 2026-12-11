//! Common imports for wiring, driving, and programming a robot with Ozton.
//!
//! Import with `use ozton::prelude::*;`. When also using the vexide prelude,
//! use [`ozton::Direction`](crate::Direction) for Ozton mechanism commands.
//!
//! ```
//! use ozton::prelude::*;
//!
//! let target: Pose = position_xyh!(0 in, 24 in, 0 deg);
//! let motion = Basic::new().with_limits(
//!     MotionLimits::new().with_wheel_speed(qty!(1.2 m/s)),
//! );
//! ```

#[cfg(not(target_os = "vexos"))]
pub use crate::math::path::{PathBuilder, Waypoint};
pub use crate::{
    Alliance,
    assist::{
        AntiTipAssist, CurvatureDrive, DriveAssist, DriveAssists, HeadingHoldAssist,
        MotorBalanceAssist, MotorHealth, MotorWarningAssist, TiltAxis,
    },
    autonomous::{ControlError, ControlResult},
    control::Pid,
    drivetrain::{
        BrakeMode, BrakeMotors, ChassisCommand, ChassisFault, Drive, Drivetrain, Footprint,
        HasBraking, HasLocalization, LateralDrive, MotionExecution, MotorAddress, WheelActuation,
        WheelCommand, WheelGearing,
        model::{Differential, DriveConfigError, Mecanum},
    },
    localization::{Localization, LocalizationBuilder},
    math::{
        geometry::Pose,
        localization::surface::{Surface, SurfaceMap},
    },
    motion::{
        AntiTipController, Arcade, Basic, Boomerang, DriveTuning, HeadingHold, Holonomic,
        Lookahead, LtvLqr, MotionChain, MotionConfig, MotionController, MotionExecutor,
        MotionLimits, MotionOutput, PurePursuit, Ramsete, RobotState, RunMotion, SettlingConfig,
        Tank, TravelDirection, capabilities::*, prepare_path,
    },
    position_xy, position_xyh, position_xyz, position_xyzh, qty, route, run, run_with_metadata,
    runtime::{
        InitResult, OztonCompete, Runtime,
        competition::{FieldRoutes, RobotRoute, RouteContext, RouteField},
    },
    shared_motors,
    tracking::{
        HasDriveWheels, Measurement, MeasurementSink, NoTracking, ReadHeading, ReadTilt, Sources,
        Tracking, TrackingSource, TracksForwardTravel, TracksHeading, TracksPosition,
        TracksVelocity,
        inertial::InertialSensorTracking,
        mount::MountFrame,
        odometric::{DifferentialTracking, wheel::TrackingWheel},
        range::{DistanceTracker, RangeRoles},
    },
    ui::Ui,
};
