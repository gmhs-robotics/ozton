//! Field switch timing in simulated milliseconds, shared by Hub and headless runs.
use ozton_field::{
    games::{GameField, GameRules, MatchFormat},
    override_game::OverrideField,
};
use serde::{Deserialize, Serialize};

use crate::protocol::{COMP_AUTONOMOUS, COMP_CONNECTED, COMP_DISABLED, COMP_SYSTEM_FIELD};

pub const DRIVER: u32 = COMP_CONNECTED | COMP_SYSTEM_FIELD;
pub const AUTONOMOUS: u32 = DRIVER | COMP_AUTONOMOUS;
pub const DISABLED: u32 = DRIVER | COMP_DISABLED;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MatchTiming {
    pub ready_s: u32,
    pub autonomous_s: u32,
    pub intermission_s: u32,
    pub driver_s: u32,
}

impl Default for MatchTiming {
    fn default() -> Self {
        let phases = OverrideField::MATCH_PORTABLE
            .rules()
            .phase_durations(MatchFormat::HeadToHead);
        Self {
            ready_s: 3,
            autonomous_s: phases.autonomous_s,
            intermission_s: 3,
            driver_s: phases.driver_s,
        }
    }
}

impl MatchTiming {
    pub fn skills(driver: bool) -> Self {
        let format = if driver {
            MatchFormat::DriverSkills
        } else {
            MatchFormat::AutonomousSkills
        };
        let phases = OverrideField::SKILLS_PORTABLE
            .rules()
            .phase_durations(format);
        Self {
            ready_s: 3,
            autonomous_s: phases.autonomous_s,
            intermission_s: 0,
            driver_s: phases.driver_s,
        }
    }

    /// A zero duration skips a phase. The field stays disabled after the match.
    pub fn phase(self, elapsed_ms: u64) -> (u32, Option<u64>) {
        let mut end = 0;
        for (seconds, flags) in [
            (self.ready_s, DISABLED),
            (self.autonomous_s, AUTONOMOUS),
            (self.intermission_s, DISABLED),
            (self.driver_s, DRIVER),
        ] {
            end += u64::from(seconds) * 1000;
            if elapsed_ms < end {
                return (flags, Some(end - elapsed_ms));
            }
        }
        (DISABLED, None)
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
    pub fn resolve(read: impl Fn(&str) -> Option<String>) -> Result<Self, serde_json::Error> {
        let mode = read("OZTON_SIM_MODE");
        Ok(
            match mode
                .as_deref()
                .map(str::trim)
                .map(str::to_ascii_lowercase)
                .as_deref()
            {
                Some("coding_skills") => Self::Match(MatchTiming::skills(false)),
                Some("driver_skills") => Self::Match(MatchTiming::skills(true)),
                Some("match") => Self::Match(
                    read("OZTON_SIM_TIMING")
                        .map(|raw| serde_json::from_str(&raw))
                        .transpose()?
                        .unwrap_or_default(),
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
        assert_eq!(t.phase(2999), (DISABLED, Some(1)));
        assert_eq!(t.phase(3000), (AUTONOMOUS, Some(15000)));
        assert_eq!(t.phase(18000), (DISABLED, Some(3000)));
        assert_eq!(t.phase(21000), (DRIVER, Some(105000)));
        assert_eq!(t.phase(126000), (DISABLED, None));
        t.intermission_s = 0;
        assert_eq!(t.phase(18000), (DRIVER, Some(105000)));
    }
}
