//! Shared hardware and competition utilities.

pub mod clock {
    //! Measured and deadline-based control ticks.

    use std::time::{Duration, Instant};

    use vexide::time::sleep_until;
    pub use vexide::time::{Sleep, sleep};

    pub const CONTROL_PERIOD: Duration = Duration::from_millis(10);

    pub struct CommandClock {
        previous: Instant,
        period: Duration,
    }

    impl CommandClock {
        pub fn new(period: Duration) -> Option<Self> {
            let previous = Instant::now();
            if period.is_zero() {
                return None;
            }
            previous.checked_add(period)?;
            Some(Self { previous, period })
        }

        /// Includes work since the previous tick and avoids catch-up bursts after a stall.
        pub async fn tick(&mut self) -> Duration {
            if let Some(deadline) = self.previous.checked_add(self.period) {
                sleep_until(deadline).await;
            }
            let now = Instant::now();
            let elapsed = now.saturating_duration_since(self.previous);
            self.previous = now;
            #[cfg(feature = "logging")]
            if const { ozton_diagnostics::channel_enabled("PROFILE") } {
                crate::profile::record(
                    crate::profile::Stage::ControlInterval,
                    elapsed,
                    self.period + Duration::from_millis(1),
                );
            }
            elapsed
        }
    }
}
pub mod competition;
pub mod control_error {
    //! A result type shared by controller, mechanism, localization, and motion callbacks.

    use ozton_drivetrain::{ChassisFault, WheelSpeedError};
    use ozton_localization::LocalizationError;
    use ozton_motion::MotionError;
    use vexide::{controller::ControllerError, smart::PortError};

    use crate::mechanism::MechanismError;

    pub type ControlResult<T = ()> = Result<T, ControlError>;

    #[derive(thiserror::Error, Debug)]
    pub enum ControlError {
        #[error("Controller unavailable: {0}")]
        Controller(#[from] ControllerError),
        #[error("{0}")]
        Mechanism(#[from] MechanismError),
        #[error("Drive fault: {0}")]
        Drive(#[from] WheelSpeedError),
        #[error("Smart port fault: {0}")]
        Port(#[from] PortError),
        #[error("Localization fault: {0}")]
        Localization(#[from] LocalizationError),
        #[error("Motion fault: {0}")]
        Motion(#[from] MotionError<PortError>),
    }

    impl From<ChassisFault<PortError>> for ControlError {
        fn from(error: ChassisFault<PortError>) -> Self {
            Self::Motion(MotionError::Drive(error))
        }
    }
}
pub use ozton_drivetrain::device;
pub mod diagnostics;
pub mod localization;
pub mod mechanism {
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
}
pub mod motor;
pub mod motor_warning;
pub mod protection;
mod startup;
pub mod task;

pub use competition::{BoundRoute, Route, RunContext, Runtime};
pub use localization::LocalizationWorker;
pub use motor_warning::{MotorHealth, MotorWarning, MotorWarningAssist};
pub use ozton_diagnostics::{log_event, log_row, profile};
pub use ozton_ui::{menu, selector};
pub use startup::{
    Application, BuildMetadata, InitResult, SourceRevision, Startup, StartupError, run,
    run_with_metadata,
};

/// Retries an initial reference until established. Reconnection preserves the zero.
#[derive(Debug, Default)]
pub struct StartupReference {
    initialized: bool,
}

impl StartupReference {
    pub fn initialize<E>(&mut self, initialize: impl FnOnce() -> Result<(), E>) -> Result<(), E> {
        if !self.initialized {
            initialize()?;
            self.initialized = true;
        }
        Ok(())
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }
}
