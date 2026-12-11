//! Motion control algorithms.

mod basic;
pub mod config;
pub use config::{
    ApproachConfig, MotionConfig, MotionLimits, MotionTiming, PathConfig, PathGuidance,
    RateFilters, SettlingConfig,
};
mod lookahead;
pub use lookahead::Lookahead;
mod pursuit;
mod seeking;

pub use basic::differential::DriveTuning;
pub use seeking::*;
mod executor;
pub use executor::*;
mod driver;
pub use driver::*;

mod bounded;
pub use bounded::{drive_until, forward_wheel_travel};
