//! Unified motion control, drive assists, and coast-aware stopping.

mod basic;
pub mod config;
mod contact;
pub mod drive;
pub mod error;
mod lookahead;
pub mod motion;
mod pursuit;
mod seeking;
pub mod stopping;
pub mod stroke;

pub use basic::differential::DriveTuning;
pub use config::{
    ApproachConfig, MotionConfig, MotionLimits, MotionTiming, PathConfig, PathGuidance,
    RateFilters, SettlingConfig,
};
pub use contact::Contact;
pub use drive::{
    AntiTip, Arcade, AssistedDriver, Curvature, DriveAssist, DriveStep, HeadingHold,
    HeadingLearningConfig, Holonomic, Tank, TiltAxis,
};
pub use error::{MotionError, PoseMotionError};
pub use lookahead::Lookahead;
pub use motion::{
    Handoff, Mirrorable, Motion, MotionContext, MotionDrive, MotionOps, MotionStep, StepMotion,
    StepStatus, Wait,
};
pub use seeking::{
    Basic, Boomerang, DifferentialModel, LtvLqr, PurePursuit, Ramsete, SeekMotion, TravelDirection,
    prepare_path, settle, try_distance_reset,
};
pub use stopping::StoppingConfig;
pub use stroke::{Stroke, StrokePair};
