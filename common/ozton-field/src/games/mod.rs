//! Traits shared by a competition game's firmware and simulator integrations.

#[cfg(feature = "override")]
#[path = "override/mod.rs"]
pub mod override_game;

use crate::{Alliance, Field};

/// A configured competition layout, with the rules for that game.
pub trait GameField: Field {
    type Rules: GameRules;

    fn rules(&self) -> Self::Rules;
}

/// Rules that can be evaluated without simulator contacts or robot hardware.
pub trait GameRules {
    fn robot_limits(&self) -> RobotLimits;
    fn phase_durations(&self, format: MatchFormat) -> PhaseDurations;
    fn autonomous_side(&self, alliance: Alliance, point_m: [f64; 2]) -> f64;
    fn overlaps_shared_area(&self, point_m: [f64; 2], radius_m: f64) -> bool;
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MatchFormat {
    HeadToHead,
    AutonomousSkills,
    DriverSkills,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PhaseDurations {
    pub autonomous_s: u32,
    pub driver_s: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotLimits {
    pub starting_span_m: f64,
    pub horizontal_span_m: f64,
    pub height_m: f64,
}
