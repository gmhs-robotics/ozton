//! Unified motion control, drive assists, and coast-aware stopping.

#[doc(hidden)]
pub mod activation;
mod basic;
pub mod config;
mod contact;
pub mod drive;
pub mod error;
mod lookahead {
    //! Fixed geometric Pure Pursuit lookahead radius.
    use ozton_math::uom::si::f64::Length;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Lookahead(Length);

    impl Lookahead {
        pub const fn fixed(radius: Length) -> Self {
            Self(radius)
        }

        pub fn valid(self) -> bool {
            self.0.value.is_finite() && self.0.value > 0.0
        }

        pub const fn nominal(self) -> Length {
            self.0
        }
    }
}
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
pub use assist::{AntiTip, HeadingHold, HeadingLearningConfig, TiltAxis};
pub use drive::{
    Arcade, ArcadeInput, Curvature, CurvatureInput, FieldCentric, Holonomic, HolonomicInput, Tank,
    TankInput,
};
pub use error::{MotionError, PoseMotionError};
pub use lookahead::Lookahead;
pub use motion::{
    AssistSet, ControllerMotion, Decision, Demand, Handoff, Limits, Mirrorable, Motion,
    MotionAssist, MotionContext, MotionController, MotionDrive, MotionInput, MotionOps, Stop, Tick,
    Wait,
};
pub use seeking::{
    Basic, Boomerang, DifferentialModel, FollowPath, LtvLqr, PurePursuit, Ramsete, SeekMotion,
    StaticPath, TravelDirection, prepare_path, settle, try_distance_reset,
};
pub use stopping::StoppingConfig;
pub use stroke::{Stroke, StrokePair};

#[cfg(test)]
mod tests;
