//! Mode lifetimes and SD logging policy.
#[cfg(all(feature = "logging", target_os = "vexos"))]
use std::sync::atomic::Ordering;

pub(crate) use ozton_motion::activation::{Token, advance, current};

// Keep SD I/O out of route execution, not the entire autonomous mode.
#[cfg(all(feature = "logging", target_os = "vexos"))]
static ROUTE_RUNNING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[cfg(all(feature = "logging", target_os = "vexos"))]
pub(crate) fn route_running() -> bool {
    ROUTE_RUNNING.load(Ordering::Relaxed)
}

mod execution;
use execution::Execution;
pub(super) use execution::Outcome;

/// Invalidates work synchronously when vexide drops an active mode future.
pub(super) struct Activation {
    token: u32,
    execution: Option<Execution>,
}

impl Activation {
    pub(super) fn enter() -> Self {
        advance();
        Self {
            token: current(),
            execution: None,
        }
    }

    /// Cancel route-owned work, while keeping the idle part of this mode scoped.
    pub(super) fn renew(&mut self) {
        advance();
        self.token = current();
    }

    pub(super) fn start(&mut self, label: &'static str, context: super::RunContext) {
        self.execution = Some(Execution::start(self.token, label, context));
    }

    pub(super) fn finish(&mut self, outcome: Outcome<'_>) {
        if let Some(execution) = self.execution.take() {
            execution.finish(outcome);
        }
    }
}

impl Drop for Activation {
    fn drop(&mut self) {
        if current() == self.token {
            advance();
        }
        self.finish(Outcome::Cancelled);
    }
}

#[cfg(test)]
#[test]
fn stale_mode_exit_cannot_cancel_a_new_activation() {
    let mut first = Activation::enter();
    let start = current();
    first.renew();
    assert_ne!(current(), start);
    let next = Activation::enter();
    let active = current();
    drop(first);
    assert_eq!(current(), active);
    drop(next);
    assert_ne!(current(), active);
}

#[test]
fn shared_switch_matches_vexide_on_all_connection_and_mode_bits() {
    use ozton_log::{CompetitionMode as Mode, CompetitionSystem as System, competition::Snapshot};
    use vexide::competition::{CompetitionMode, CompetitionStatus, CompetitionSystem};
    for bits in 0..16 {
        let vex = CompetitionStatus::from_bits_retain(bits);
        let state = Snapshot::from_flags(vex.bits());
        assert_eq!(
            state.mode(),
            match vex.mode() {
                CompetitionMode::Disabled => Mode::Disabled,
                CompetitionMode::Autonomous => Mode::Autonomous,
                CompetitionMode::Driver => Mode::DriverControl,
            }
        );
        assert_eq!(
            state.status().system,
            match vex.system() {
                None => System::Disconnected,
                Some(CompetitionSystem::CompetitionSwitch) => System::CompetitionSwitch,
                Some(CompetitionSystem::FieldControl) => System::FieldControl,
            }
        );
        assert_eq!(state.clock, None);
    }
}
