//! Assemble a motion model with its independent tracking and localization systems.

#[cfg(feature = "vex")]
pub(crate) mod vex;

/// A drivetrain consists strictly of a model, a tracking system, and a localizer.
/// Pass this bundle to a motion with `.run(&mut drivetrain)`.
pub struct Drivetrain<M, T = (), L = ()> {
    pub model: M,
    pub tracking: T,
    pub localization: L,
}

impl<M, T, L> Drivetrain<M, T, L> {
    /// Bundle the configured hardware and estimator without starting a task.
    pub const fn new(model: M, tracking: T, localization: L) -> Self {
        Self {
            model,
            tracking,
            localization,
        }
    }
}
