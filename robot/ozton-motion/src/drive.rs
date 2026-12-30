//! Typed, continuous driver motions. Independent assists live on MotionOps.
//!
//! A tank mapping cannot be supplied to arcade control.
//! ```compile_fail,E0308
//! use ozton_motion::{Arcade, TankInput};
//! Arcade::new().hold(TankInput {left: 0., right: 0.}, std::time::Duration::ZERO);
//! ```
//!
//! A differential model cannot accept lateral motion.
//! ```compile_fail
//! use ozton_drivetrain::{Drivetrain, Differential};
//! use ozton_motion::{Holonomic, HolonomicInput, Motion};
//! async fn drive(dt: &mut Drivetrain<Differential>) {
//!     let input = HolonomicInput {right: 1., forward: 0., turn: 0.};
//!     Holonomic::new().hold(input, std::time::Duration::from_secs(1)).run(dt).await.unwrap();
//! }
//! ```
mod controllers;
mod step;

pub use controllers::*;
pub use step::{ArcadeInput, CurvatureInput, DriverMotion, HolonomicInput, TankInput};
