//! Installed devices and the power connections between them.
pub mod electrical;
pub mod mechanical;
mod profile;
pub mod sensors;
pub use electrical::{battery::BatteryComponent, brain::BrainComponent, smart_port};
pub use mechanical::{chassis, gear, polycarbonate, spring, wheel};
pub use profile::{ComponentProfiles, FreeBodyPose, Perturbation, Sensor};
pub use sensors::{distance, imu, rotation};
