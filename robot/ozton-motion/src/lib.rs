//! Unified motion control, drive assists, and coast-aware stopping.

#[doc(hidden)]
pub mod activation;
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
pub mod assist;
pub use assist::{
    AntiTip, HeadingHold, HeadingLearningConfig, LiftSlowdown, SpeedToggle, TiltAxis,
};
pub use drive::{
    Arcade, ArcadeInput, Curvature, CurvatureInput, FieldCentric, Holonomic, HolonomicInput, Tank,
    TankInput,
};
pub use error::{MotionError, PoseMotionError};
pub use lookahead::Lookahead;
pub use motion::{
    AssistSet, ControllerMotion, Decision, Demand, Handoff, Limits, Mirrorable, Motion,
    MotionAssist, MotionContext, MotionController, MotionDrive, MotionOps, Stop, Tick, Wait,
};
pub use seeking::{
    Basic, Boomerang, DifferentialModel, FollowPath, LtvLqr, PurePursuit, Ramsete, SeekMotion,
    StaticPath, TravelDirection, prepare_path, settle, try_distance_reset,
};
pub use stopping::StoppingConfig;
pub use stroke::{Stroke, StrokePair};

#[cfg(test)]
mod tests;
