//! Published Override robot size limits and autonomous field boundaries.

use crate::{
    Alliance,
    catalog::{match_timing, referee},
    games::{GameRules, MatchFormat, PhaseDurations, RobotLimits},
};

#[derive(Clone, Copy, Debug)]
pub struct Rules;

impl Rules {
    pub const STARTING_SPAN_M: f64 = referee::STARTING_SPAN_M;
    pub const TOTAL_MOTOR_LIMIT_W: f64 = referee::TOTAL_MOTOR_LIMIT_W;
    pub const DRIVETRAIN_MOTOR_LIMIT_W: f64 = referee::DRIVETRAIN_MOTOR_LIMIT_W;
}

impl GameRules for Rules {
    fn robot_limits(&self) -> RobotLimits {
        RobotLimits {
            starting_span_m: Self::STARTING_SPAN_M,
            horizontal_span_m: referee::HORIZONTAL_SPAN_M,
            height_m: referee::HEIGHT_M,
        }
    }

    fn phase_durations(&self, format: MatchFormat) -> PhaseDurations {
        let (autonomous_s, driver_s) = match format {
            MatchFormat::HeadToHead => (match_timing::AUTONOMOUS_S, match_timing::DRIVER_S),
            MatchFormat::AutonomousSkills => (match_timing::SKILLS_S, 0),
            MatchFormat::DriverSkills => (0, match_timing::SKILLS_S),
        };
        PhaseDurations {
            autonomous_s: autonomous_s as u32,
            driver_s: driver_s as u32,
        }
    }

    fn autonomous_side(&self, alliance: Alliance, point_m: [f64; 2]) -> f64 {
        super::referee::autonomous_side(alliance, point_m)
    }

    fn overlaps_shared_area(&self, point_m: [f64; 2], radius_m: f64) -> bool {
        super::referee::overlaps_shared_area(point_m, radius_m)
    }
}
