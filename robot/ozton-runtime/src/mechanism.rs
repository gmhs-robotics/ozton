//! Common failures for fallible mechanism commands.

use vexide::smart::PortError;

use crate::protection::ProgressFault;

pub type MechanismResult<T = ()> = Result<T, MechanismError>;

#[derive(thiserror::Error, Debug, Clone, Copy, PartialEq, Eq)]
pub enum MechanismError {
    #[error("Mechanism port fault: {0}")]
    Port(#[from] PortError),
    #[error("Mechanism protection: {0:?}")]
    Protection(#[from] ProgressFault),
    #[error("Invalid mechanism feedback")]
    InvalidFeedback,
    #[error("Invalid mechanism target")]
    InvalidTarget,
    #[error("Mechanism command timed out")]
    Timeout,
    #[error("Mechanism command cancelled")]
    Cancelled,
    #[error("Mechanism control tick delayed")]
    ControlGap,
}

/// A mechanism serviced by a scoped background worker.
pub trait Mechanism<E> {
    fn update(
        &mut self,
        _mode: vexide::competition::CompetitionMode,
        _dt: core::time::Duration,
    ) -> Result<(), E> {
        Ok(())
    }

    fn stop(&mut self) -> Result<(), E> {
        Ok(())
    }
}

impl<E> Mechanism<E> for () {}
