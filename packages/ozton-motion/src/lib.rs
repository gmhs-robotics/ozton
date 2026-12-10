//! Motion control algorithms.

mod basic;
pub mod config;
pub use config::{
    ApproachConfig, MotionConfig, MotionLimits, MotionTiming, PathConfig, PathGuidance,
    RateFilters, SettlingConfig, TerminalGuidance,
};
mod lookahead;
pub use lookahead::{Lookahead, LookaheadContext, LookaheadPoint};
mod pursuit;
mod seeking;
#[cfg(not(target_os = "vexos"))]
pub mod simulation;
#[cfg(not(target_os = "vexos"))]
pub mod racing;

pub use basic::differential::DriveTuning;
pub use seeking::*;
