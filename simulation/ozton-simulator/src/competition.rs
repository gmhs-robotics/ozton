//! Field switch timing in simulated milliseconds, shared by Hub and headless runs.
use ozton_game::games::MatchFormat;
use ozton_log::competition::Schedule;
pub use ozton_log::{
    CompetitionMode,
    competition::{AUTONOMOUS, DISABLED, DRIVER, MatchClock, MatchStage, Snapshot},
};
use serde::{Deserialize, Serialize};

use crate::games::ProjectGame;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MatchTiming {
    pub ready_s: u32,
    pub autonomous_s: u32,
    pub intermission_s: u32,
    pub driver_s: u32,
}

impl Default for MatchTiming {
    fn default() -> Self {
        Self::preset(ProjectGame::default(), crate::MatchMode::HeadToHead)
    }
}
impl MatchTiming {
    pub fn preset(game: ProjectGame, mode: crate::MatchMode) -> Self {
        use crate::MatchMode;
        let format = match mode {
            MatchMode::CodingSkills => MatchFormat::AutonomousSkills,
            MatchMode::DriverSkills => MatchFormat::DriverSkills,
            _ => MatchFormat::HeadToHead,
        };
        let phases = game.phase_durations(format);
        Self {
            ready_s: 3,
            autonomous_s: phases.autonomous_s,
            intermission_s: if matches!(format, MatchFormat::HeadToHead) {
                3
            } else {
                0
            },
            driver_s: phases.driver_s,
        }
    }
    pub fn snapshot(self, elapsed_ms: u64) -> Snapshot {
        Schedule {
            ready_s: self.ready_s,
            autonomous_s: self.autonomous_s,
            intermission_s: self.intermission_s,
            driver_s: self.driver_s,
        }
        .at(elapsed_ms)
    }

    pub fn phase(self, elapsed_ms: u64) -> (u32, Option<u64>) {
        let state = self.snapshot(elapsed_ms);
        (state.flags, state.clock.and_then(|c| c.remaining_ms))
    }

    pub fn stage(self, elapsed_ms: u64) -> (MatchStage, Option<u64>) {
        let clock = self.snapshot(elapsed_ms).clock.expect("scheduled match");
        (clock.stage, clock.remaining_ms)
    }
}

/// The same launch settings drive the SDK field switch and headless stop policy.
#[derive(Clone, Copy, Debug)]
pub enum RunMode {
    Disabled,
    Autonomous,
    Driver,
    Match(MatchTiming),
}

impl RunMode {
    pub fn resolve(
        game: ProjectGame,
        read: impl Fn(&str) -> Option<String>,
    ) -> Result<Self, serde_json::Error> {
        let mode = read("OZTON_SIM_MODE");
        Ok(
            match mode
                .as_deref()
                .map(str::trim)
                .map(str::to_ascii_lowercase)
                .as_deref()
            {
                Some("coding_skills") => {
                    Self::Match(MatchTiming::preset(game, crate::MatchMode::CodingSkills))
                }
                Some("driver_skills") => {
                    Self::Match(MatchTiming::preset(game, crate::MatchMode::DriverSkills))
                }
                Some("match") => Self::Match(
                    read("OZTON_SIM_TIMING")
                        .map(|raw| serde_json::from_str(&raw))
                        .transpose()?
                        .unwrap_or_else(|| MatchTiming::preset(game, crate::MatchMode::HeadToHead)),
                ),
                Some("driver" | "opcontrol") => Self::Driver,
                Some("manual" | "disabled") => Self::Disabled,
                None if read("OZTON_SIM_MANUAL").is_some() => Self::Disabled,
                _ => Self::Autonomous,
            },
        )
    }
}
