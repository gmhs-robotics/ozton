//! Field switch timing in simulated milliseconds, shared by Hub and headless runs.
use ozton_game::games::MatchFormat;
use serde::{Deserialize, Serialize};

use crate::{
    games::ProjectGame,
    protocol::{COMP_AUTONOMOUS, COMP_CONNECTED, COMP_DISABLED, COMP_SYSTEM_FIELD},
};

pub const DRIVER: u32 = COMP_CONNECTED | COMP_SYSTEM_FIELD;
pub const AUTONOMOUS: u32 = DRIVER | COMP_AUTONOMOUS;
pub const DISABLED: u32 = DRIVER | COMP_DISABLED;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MatchStage {
    Ready,
    Autonomous,
    Intermission,
    Driver,
    Complete,
}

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
    /// A zero duration skips a phase. The field stays disabled after the match.
    pub fn phase(self, elapsed_ms: u64) -> (u32, Option<u64>) {
        let (stage, left) = self.stage(elapsed_ms);
        let flags = match stage {
            MatchStage::Autonomous => AUTONOMOUS,
            MatchStage::Driver => DRIVER,
            _ => DISABLED,
        };
        (flags, left)
    }

    /// The scoreboard and the simulated field switch share the same phase boundaries.
    pub fn stage(self, elapsed_ms: u64) -> (MatchStage, Option<u64>) {
        let mut end = 0;
        for (seconds, stage) in [
            (self.ready_s, MatchStage::Ready),
            (self.autonomous_s, MatchStage::Autonomous),
            (self.intermission_s, MatchStage::Intermission),
            (self.driver_s, MatchStage::Driver),
        ] {
            end += u64::from(seconds) * 1000;
            if elapsed_ms < end {
                return (stage, Some(end - elapsed_ms));
            }
        }
        (MatchStage::Complete, None)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_boundaries_and_skips() {
        let mut t = MatchTiming::default();
        assert_eq!(t.stage(0), (MatchStage::Ready, Some(3000)));
        assert_eq!(t.stage(18000), (MatchStage::Intermission, Some(3000)));
        assert_eq!(t.stage(126000), (MatchStage::Complete, None));
        assert_eq!(t.phase(2999), (DISABLED, Some(1)));
        assert_eq!(t.phase(3000), (AUTONOMOUS, Some(15000)));
        assert_eq!(t.phase(18000), (DISABLED, Some(3000)));
        assert_eq!(t.phase(21000), (DRIVER, Some(105000)));
        assert_eq!(t.phase(126000), (DISABLED, None));
        t.intermission_s = 0;
        assert_eq!(t.phase(18000), (DRIVER, Some(105000)));
    }
}
