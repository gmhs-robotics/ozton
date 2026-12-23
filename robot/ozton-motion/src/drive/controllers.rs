use super::AssistedDriver;

/// Differential arcade driver controller (single-tick `MotionStep`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Arcade {
    pub(super) deadband: f64,
}

impl Arcade {
    pub const fn new() -> Self {
        Self { deadband: 0.0 }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    #[must_use]
    pub const fn with_assist<A>(self, assist: A) -> AssistedDriver<Self, A> {
        AssistedDriver {
            controller: self,
            assist,
        }
    }

    pub fn command(&mut self, forward: f64, turn: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [0.0, forward, turn],
        }
    }
}

/// Differential tank driver controller (single-tick `MotionStep`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Tank {
    pub(super) deadband: f64,
}

impl Tank {
    pub const fn new() -> Self {
        Self { deadband: 0.0 }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    pub fn command(&mut self, left: f64, right: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [0.0, (left + right) * 0.5, (left - right) * 0.5],
        }
    }
}

/// Cheesy / curvature differential driver controller.
#[derive(Clone, Copy, Debug)]
pub struct Curvature {
    pub(super) deadband: f64,
    pub(super) quick_turn_threshold: f64,
}

impl Default for Curvature {
    fn default() -> Self {
        Self::new()
    }
}

impl Curvature {
    pub const fn new() -> Self {
        Self {
            deadband: 0.0,
            quick_turn_threshold: 0.1,
        }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    #[must_use]
    pub const fn with_assist<A>(self, assist: A) -> AssistedDriver<Self, A> {
        AssistedDriver {
            controller: self,
            assist,
        }
    }

    pub fn command(&mut self, throttle: f64, turn: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [0.0, throttle, turn],
        }
    }
}

/// Holonomic driver controller (supports optional field-centric rotation).
#[derive(Clone, Copy, Debug, Default)]
pub struct Holonomic {
    pub(super) deadband: f64,
    pub(super) field_centric: bool,
}

impl Holonomic {
    pub const fn new() -> Self {
        Self {
            deadband: 0.0,
            field_centric: false,
        }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    #[must_use]
    pub const fn field_centric(mut self) -> Self {
        self.field_centric = true;
        self
    }

    pub fn command(&mut self, right: f64, forward: f64, turn: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [right, forward, turn],
        }
    }
}

/// Single-tick command produced by `Arcade`/`Tank`/`Curvature`/`Holonomic`.
/// Implements [`MotionStep`] directly.
pub struct DriveStep<'a, C, A> {
    pub(super) controller: &'a mut C,
    pub(super) assist: Option<&'a mut A>,
    pub(super) axes: [f64; 3],
}
