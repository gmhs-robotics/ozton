//! Typed motion controller templates returning composable `SeekMotion` values.
use std::time::Duration;

use ozton_math::{
    geometry::{DVec2, Pose},
    uom::si::f64::{Angle, Length, Velocity},
};

use super::{
    Engine, FollowPath, TravelDirection,
    seek::{Command, SeekMotion},
};
use crate::{DriveTuning, Lookahead, MotionConfig, MotionLimits, PathGuidance, StoppingConfig};

macro_rules! controller {
    ($(#[$doc:meta])* $name:ident, $guidance:expr) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct $name {
            engine: Engine,
        }

        impl Default for $name {
            fn default() -> Self {
                Self::new()
            }
        }

        impl $name {
            pub const fn new() -> Self {
                let mut config = MotionConfig::DEFAULT;
                config.path.guidance = $guidance;
                Self {
                    engine: Engine { config, travel: None },
                }
            }

            pub const fn config(self) -> MotionConfig {
                self.engine.config
            }

            #[must_use]
            pub const fn with_config(mut self, mut config: MotionConfig) -> Self {
                if !matches!((self.engine.config.path.guidance, config.path.guidance),
                    (PathGuidance::Ramsete {..}, PathGuidance::Ramsete {..}) |
                    (PathGuidance::Lqr {..}, PathGuidance::Lqr {..})) {
                    config.path.guidance = self.engine.config.path.guidance;
                }
                self.engine.config = config;
                self
            }

            #[must_use]
            pub const fn with_limits(mut self, limits: MotionLimits) -> Self {
                self.engine.config.limits = limits;
                self
            }

            #[must_use]
            pub const fn with_tuning(mut self, tuning: DriveTuning) -> Self {
                self.engine.config.tuning = tuning;
                self
            }

            #[must_use]
            pub const fn with_stopping(mut self, stopping: StoppingConfig) -> Self {
                self.engine.config.settling = stopping;
                self
            }

            #[must_use]
            pub const fn with_settling(self, settling: StoppingConfig) -> Self {
                self.with_stopping(settling)
            }

            #[must_use]
            pub const fn with_rates(mut self, rates: crate::RateFilters) -> Self {
                self.engine.config.rates = rates;
                self
            }

            #[must_use]
            pub const fn with_timing(mut self, timing: crate::MotionTiming) -> Self {
                self.engine.config.timing = timing;
                self
            }

            #[must_use]
            pub const fn with_approach(mut self, approach: crate::ApproachConfig) -> Self {
                self.engine.config.approach = approach;
                self
            }

            #[must_use]
            pub const fn with_wheel_speed(mut self, speed: Velocity) -> Self {
                self.engine.config.limits = self.engine.config.limits.with_wheel_speed(speed);
                self
            }

            #[must_use]
            pub const fn with_timeout(mut self, timeout: Duration) -> Self {
                self.engine.config.timing = self.engine.config.timing.with_stage_timeout(timeout);
                self
            }

            #[must_use]
            pub const fn with_travel(mut self, travel: TravelDirection) -> Self {
                self.engine.travel = Some(travel);
                self
            }
        }
    };
}

controller!(
    /// Conventional distance, point, heading, swing, arc, and straight-pose PID.
    Basic,
    PathGuidance::PurePursuit
);
controller!(
    /// Continuous Boomerang pose feedback.
    Boomerang,
    PathGuidance::PurePursuit
);
controller!(
    /// Geometric lookahead trajectory tracking.
    PurePursuit,
    PathGuidance::PurePursuit
);
controller!(
    /// Nonlinear RAMSETE trajectory tracking.
    Ramsete,
    PathGuidance::RAMSETE
);
controller!(
    /// Finite-horizon discrete LTV-LQR trajectory tracking.
    LtvLqr,
    PathGuidance::LQR
);

impl Basic {
    pub fn forward(self, distance: Length) -> SeekMotion<'static> {
        SeekMotion::new(
            self.engine,
            Command::Travel(distance, TravelDirection::Forward),
        )
    }
    pub fn backward(self, distance: Length) -> SeekMotion<'static> {
        SeekMotion::new(
            self.engine,
            Command::Travel(distance, TravelDirection::Backward),
        )
    }
    pub fn turn_to(self, heading: Angle) -> SeekMotion<'static> {
        self.to_heading(heading)
    }
    pub fn turn_by(self, sweep: Angle) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Relative(sweep))
    }
    pub fn face(self, point: DVec2) -> SeekMotion<'static> {
        self.toward(point)
    }
    pub fn go_to(self, point: DVec2) -> SeekMotion<'static> {
        self.to_point(point)
    }
    /// Bring a fixed robot-local point (right, forward in metres) onto a field point.
    /// The forward component sets travel direction. Zero offset behaves like `go_to`.
    /// A purely lateral offset cannot steer the tool onto the point and is rejected.
    pub fn go_to_with_offset(self, target: DVec2, offset: DVec2) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Point(target, offset))
    }

    pub fn go_to_pose(self, pose: Pose) -> SeekMotion<'static> {
        self.to_pose(pose)
    }
    pub fn swing_to(self, heading: Angle) -> SeekMotion<'static> {
        self.swing_to_heading(heading)
    }
    pub fn turn_then_drive_to(self, point: DVec2) -> SeekMotion<'static> {
        self.straight_to(point)
    }
    pub fn drive_to_projection(self, point: DVec2) -> SeekMotion<'static> {
        self.forward_to(point)
    }

    pub fn distance(self, distance: Length) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Distance(distance))
    }

    pub fn forward_to(self, point: DVec2) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::ForwardTo(point))
    }

    pub fn straight_to(self, point: DVec2) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::StraightPoint(point))
    }

    pub fn to_heading(self, heading: Angle) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Heading(heading))
    }

    pub fn heading(self, heading: Angle) -> SeekMotion<'static> {
        self.to_heading(heading)
    }

    pub fn toward(self, point: DVec2) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::TurnPoint(point))
    }

    pub fn to_point(self, point: DVec2) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Point(point, DVec2::ZERO))
    }

    pub fn point(self, point: DVec2) -> SeekMotion<'static> {
        self.to_point(point)
    }

    pub fn to_pose(self, pose: Pose) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::StraightPose(pose))
    }

    pub fn arc(self, radius: Length, sweep: Angle) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Arc(radius, sweep))
    }

    pub fn swing_to_heading(self, heading: Angle) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Swing(heading))
    }
}

impl Boomerang {
    pub fn go_to_pose(self, pose: Pose) -> SeekMotion<'static> {
        self.to_pose(pose)
    }
    pub fn to_pose(self, pose: Pose) -> SeekMotion<'static> {
        SeekMotion::new(self.engine, Command::Pose(pose))
    }

    pub fn pose(self, pose: Pose) -> SeekMotion<'static> {
        self.to_pose(pose)
    }

    #[must_use]
    pub const fn with_lead(mut self, lead: f64) -> Self {
        self.engine.config.approach = self.engine.config.approach.with_boomerang_lead(lead);
        self
    }
}

impl PurePursuit {
    #[must_use]
    pub const fn with_lookahead(mut self, radius: Lookahead) -> Self {
        self.engine.config.path = self.engine.config.path.with_lookahead(radius);
        self
    }

    #[must_use]
    pub const fn with_maximum_cross_track_error(mut self, error: Length) -> Self {
        self.engine.config.path = self
            .engine
            .config
            .path
            .with_maximum_cross_track_error(error);
        self
    }
}

impl Ramsete {
    #[must_use]
    pub const fn with_gains(mut self, b: f64, zeta: f64) -> Self {
        self.engine.config.path.guidance = PathGuidance::Ramsete { b, zeta };
        self
    }
}

impl LtvLqr {
    #[must_use]
    pub const fn with_weights(mut self, state: [f64; 3], input: [f64; 2]) -> Self {
        self.engine.config.path.guidance = PathGuidance::Lqr { state, input };
        self
    }
}

macro_rules! path_follower {
    ($($name:ident),+ $(,)?) => {$(
        impl $name {
            /// Check arrival at this robot-local point (right, forward in metres).
            /// The trajectory itself still describes the drivetrain origin.
            #[must_use]
            pub const fn with_arrival_reference(mut self, point: DVec2) -> Self {
                self.engine.config.path.arrival_reference = point;
                self
            }

            /// Allow a separate pose controller to turn or reverse near the endpoint.
            /// By default the follower owns the entire approach.
            #[must_use]
            pub const fn with_terminal_pose_correction(mut self, enabled: bool) -> Self {
                self.engine.config.path.terminal_pose_correction = enabled;
                self
            }

            /// Bind a generated [`crate::StaticPath`] or a borrowed [`ozton_math::path::Path`].
            /// The guarded run checks compatibility before any segment moves.
            pub fn follow<'a>(self, path: impl Into<FollowPath<'a>>) -> SeekMotion<'a> {
                SeekMotion::new(self.engine, Command::Path(path.into()))
            }
        }
    )+};
}

path_follower!(PurePursuit, Ramsete, LtvLqr);
