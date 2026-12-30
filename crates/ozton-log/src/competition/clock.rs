//! Pure field switch and clock arithmetic. The caller supplies all durations and time.
use super::{CompetitionMode as Mode, CompetitionStatus, CompetitionSystem};

pub const COMP_DISABLED: u32 = 1 << 0;
pub const COMP_AUTONOMOUS: u32 = 1 << 1;
pub const COMP_CONNECTED: u32 = 1 << 2;
pub const COMP_SYSTEM_FIELD: u32 = 1 << 3;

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

impl MatchStage {
    pub fn named(name: &str) -> Option<Self> {
        [
            Self::Ready,
            Self::Autonomous,
            Self::Intermission,
            Self::Driver,
            Self::Complete,
        ]
        .into_iter()
        .find(|s| s.name() == name)
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Ready => "ready",
            Self::Autonomous => "autonomous",
            Self::Intermission => "intermission",
            Self::Driver => "driver",
            Self::Complete => "complete",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MatchClock {
    pub stage: MatchStage,
    pub elapsed_ms: u64,
    pub remaining_ms: Option<u64>,
}

/// A physical or manually controlled switch has no known match clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    pub flags: u32,
    pub clock: Option<MatchClock>,
}

impl Default for Snapshot {
    fn default() -> Self {
        Self::from_flags(COMP_DISABLED)
    }
}

impl Snapshot {
    pub const fn from_flags(flags: u32) -> Self {
        Self { flags, clock: None }
    }

    pub const fn enabled(self) -> bool {
        self.flags & COMP_DISABLED == 0
    }

    pub const fn selected(self) -> Mode {
        if self.flags & COMP_AUTONOMOUS != 0 {
            Mode::Autonomous
        } else {
            Mode::DriverControl
        }
    }

    pub const fn mode(self) -> Mode {
        if self.enabled() {
            self.selected()
        } else {
            Mode::Disabled
        }
    }

    pub const fn status(self) -> CompetitionStatus {
        let system = if self.flags & COMP_CONNECTED == 0 {
            CompetitionSystem::Disconnected
        } else if self.flags & COMP_SYSTEM_FIELD != 0 {
            CompetitionSystem::FieldControl
        } else {
            CompetitionSystem::CompetitionSwitch
        };
        CompetitionStatus {
            mode: self.mode(),
            system,
        }
    }
}

pub struct Schedule {
    pub ready_s: u32,
    pub autonomous_s: u32,
    pub intermission_s: u32,
    pub driver_s: u32,
}

impl Schedule {
    pub fn at(self, elapsed_ms: u64) -> Snapshot {
        use MatchStage::*;
        let mut end = 0;
        let mut selected = if self.autonomous_s > 0 {
            AUTONOMOUS
        } else {
            DRIVER
        };
        for (seconds, stage) in [
            (self.ready_s, Ready),
            (self.autonomous_s, Autonomous),
            (self.intermission_s, Intermission),
            (self.driver_s, Driver),
        ] {
            if seconds == 0 {
                continue;
            }
            end += u64::from(seconds) * 1000;
            if stage == Driver {
                selected = DRIVER;
            }
            if elapsed_ms < end {
                let flags = match stage {
                    Autonomous | Driver => selected,
                    _ => selected | COMP_DISABLED,
                };
                return Snapshot {
                    flags,
                    clock: Some(MatchClock {
                        stage,
                        elapsed_ms,
                        remaining_ms: Some(end - elapsed_ms),
                    }),
                };
            }
        }
        Snapshot {
            flags: selected | COMP_DISABLED,
            clock: Some(MatchClock {
                stage: Complete,
                elapsed_ms,
                remaining_ms: None,
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_switch_states_preserve_selection_even_when_disabled_or_disconnected() {
        for flags in 0..16 {
            let snapshot = Snapshot::from_flags(flags);
            let selected = if flags & 2 == 0 {
                Mode::DriverControl
            } else {
                Mode::Autonomous
            };
            let mode = if flags & 1 == 0 {
                selected
            } else {
                Mode::Disabled
            };
            let system = match flags & 12 {
                12 => CompetitionSystem::FieldControl,
                4 => CompetitionSystem::CompetitionSwitch,
                _ => CompetitionSystem::Disconnected,
            };
            assert_eq!(snapshot.selected(), selected);
            assert_eq!(snapshot.status(), CompetitionStatus { mode, system });
            assert_eq!(snapshot.clock, None);
        }
    }

    #[test]
    fn transitions_skip_empty_periods_and_remain_disabled_after_completion() {
        use MatchStage::*;
        for mask in 0..16_u32 {
            let schedule = || Schedule {
                ready_s: mask & 1,
                autonomous_s: (mask >> 1) & 1,
                intermission_s: (mask >> 2) & 1,
                driver_s: (mask >> 3) & 1,
            };
            let mut elapsed = 0;
            for (i, stage) in [Ready, Autonomous, Intermission, Driver]
                .into_iter()
                .enumerate()
            {
                if mask & (1 << i) == 0 {
                    continue;
                }
                for delta in [0, 999] {
                    let s = schedule().at(elapsed + delta);
                    assert_eq!(s.clock.unwrap().stage, stage);
                    assert_eq!(s.clock.unwrap().remaining_ms, Some(1000 - delta));
                    assert_eq!(s.enabled(), matches!(stage, Autonomous | Driver));
                }
                elapsed += 1000;
            }
            for t in [elapsed, u64::MAX] {
                let s = schedule().at(t);
                assert_eq!(s.mode(), Mode::Disabled);
                assert_eq!(s.clock.unwrap().stage, Complete);
                assert_eq!(s.clock.unwrap().remaining_ms, None);
            }
        }
    }
}
