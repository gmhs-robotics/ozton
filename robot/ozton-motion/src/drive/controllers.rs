use std::task::Context;

use super::step::*;
use crate::ControllerMotion;

/// Differential arcade driving.
#[derive(Clone, Copy, Debug, Default)]
pub struct Arcade {
    pub(super) deadband: f64,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Tank {
    pub(super) deadband: f64,
}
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
    pub const fn with_quick_turn_threshold(mut self, value: f64) -> Self {
        self.quick_turn_threshold = value;
        self
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Holonomic {
    pub(super) deadband: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct FieldCentric(pub(super) Holonomic);
impl Holonomic {
    pub const fn field_centric(self) -> FieldCentric {
        FieldCentric(self)
    }
}
impl FieldCentric {
    pub const fn with_deadband(self, value: f64) -> Self {
        Self(self.0.with_deadband(value))
    }
}

macro_rules! driver {
    ($name:ident, $input:ty, $init:expr) => {
        impl $name {
            pub const fn new() -> Self {
                $init
            }
            #[must_use]
            pub const fn with_deadband(mut self, value: f64) -> Self {
                self.deadband = value;
                self
            }
        }
        live!($name, $input);
    };
}
macro_rules! live {
    ($name:ident,$input:ty) => {
        impl $name {
            /// Sample once per tick. Read failure ends the motion with a brake.
            pub fn drive<F, E>(
                self,
                mut read: F,
            ) -> DriverMotion<Self, impl FnMut(&mut Context<'_>) -> Result<Option<$input>, E>>
            where
                F: FnMut() -> Result<$input, E>,
                E: std::error::Error + 'static,
            {
                self.drive_with_context(move |_| read().map(Some))
            }
            /// Return None for recoverable input loss. The executor brakes and resets assists.
            pub fn drive_with_context<F, E>(self, read: F) -> DriverMotion<Self, F>
            where
                F: FnMut(&mut Context<'_>) -> Result<Option<$input>, E>,
                E: std::error::Error + 'static,
            {
                ControllerMotion(Live(self, read))
            }
            /// Hold a single input for a bounded time, using the same mixer as live control.
            pub fn hold(
                self,
                input: $input,
                duration: std::time::Duration,
            ) -> ControllerMotion<Held<Self, $input>> {
                ControllerMotion(Held(self, input, duration))
            }
        }
    };
}
driver!(Arcade, ArcadeInput, Self { deadband: 0. });
driver!(Tank, TankInput, Self { deadband: 0. });
driver!(
    Curvature,
    CurvatureInput,
    Self {
        deadband: 0.,
        quick_turn_threshold: 0.1
    }
);
driver!(Holonomic, HolonomicInput, Self { deadband: 0. });
live!(FieldCentric, HolonomicInput);
