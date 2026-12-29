//! Authoritative physical mass, electrical load, and engineering material density specifications
//! for VEX V5 hardware components and standard robotics materials.
//!
//! Used by both `ozton-onshape-import` (hybrid real VEX + aluminum/steel/plastic + custom Onshape
//! mass calculation) and `ozton-simulator` (first-class component models for Brain, Battery,
//! Motors, Wheels, and Sensors).

use serde::{Deserialize, Serialize};

use crate::{
    engineering,
    motor::MotorGearset,
    spec::{CadSensorKind, SensorKind},
};

/// Official VEX V5 Robot Brain (276-4810) mass in kg (~0.84 lbs).
pub const VEX_BRAIN_MASS_KG: f64 = engineering::brain::MASS_KG;
/// Idle VEX V5 Brain + LCD + Radio current draw in Amps.
pub const VEX_BRAIN_IDLE_DRAW_A: f64 = engineering::brain::IDLE_DRAW_A;

/// Official VEX V5 Robot Battery LiFePO4 (276-4811) mass in kg (~0.91 lbs).
pub const VEX_BATTERY_MASS_KG: f64 = engineering::battery::MASS_KG;

/// Official VEX V5 Smart Motor 11W (276-4840) mass in kg (~0.34 lbs).
pub const VEX_MOTOR_11W_MASS_KG: f64 = engineering::v5_motor::MASS_KG;
/// Official VEX V5 Smart Motor 5.5W (276-4842 / 276-7040) mass in kg (~0.21 lbs).
pub const VEX_MOTOR_5_5W_MASS_KG: f64 = engineering::exp_motor::MASS_KG;

/// Official VEX V5 Smart Sensor masses (kg) and nominal Smart Port bus currents (A).
pub const VEX_IMU_MASS_KG: f64 = engineering::imu_device::MASS_KG;
pub const VEX_IMU_CURRENT_A: f64 = engineering::imu_device::CURRENT_A;
pub const VEX_DISTANCE_MASS_KG: f64 = engineering::distance_device::MASS_KG;
pub const VEX_DISTANCE_CURRENT_A: f64 = engineering::distance_device::CURRENT_A;
pub const VEX_ROTATION_MASS_KG: f64 = engineering::rotation_device::MASS_KG;
pub const VEX_ROTATION_CURRENT_A: f64 = engineering::rotation_device::CURRENT_A;
pub use crate::{
    components::electrical::radio::{VEX_RADIO_CURRENT_A, VEX_RADIO_MASS_KG},
    materials::MaterialKind,
};

/// Strategy used to compute body masses when compiling a `RobotCadBundle`.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MassMode {
    /// Real official VEX component weights (motors, wheels, Brain, Battery, sensors) +
    /// real 6061 aluminum / steel / acetal / nylon volume calculations + Onshape mass for custom parts.
    #[default]
    VexAndOnshapeHybrid,
    /// Scale all body masses proportionally to Onshape's reported assembly mass properties.
    OnshapeReported,
}

/// Transparent mass accounting stored in `the robot model’s CAD constraints` so users can inspect exact VEX,
/// material, custom-part, and Onshape-reported masses side by side.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct MassBreakdown {
    pub vex_components_kg: f64,
    pub aluminum_kg: f64,
    pub steel_kg: f64,
    pub plastics_and_gears_kg: f64,
    pub custom_parts_kg: f64,
    pub calculated_total_kg: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_reported_kg: Option<f64>,
    pub onshape_mass_missing_count: u32,
}

pub const fn vex_motor_mass_kg(gearset: MotorGearset) -> f64 {
    match gearset {
        MotorGearset::Exp => VEX_MOTOR_5_5W_MASS_KG,
        MotorGearset::Red | MotorGearset::Green | MotorGearset::Blue => VEX_MOTOR_11W_MASS_KG,
    }
}

pub use crate::components::mechanical::{
    gears::fallback_mass_kg as vex_gear_fallback_mass_kg,
    wheels::fallback_mass_kg as vex_wheel_mass_kg,
};

pub const fn vex_cad_sensor_mass_kg(kind: CadSensorKind) -> f64 {
    match kind {
        CadSensorKind::Imu => VEX_IMU_MASS_KG,
        CadSensorKind::Distance => VEX_DISTANCE_MASS_KG,
        CadSensorKind::Rotation => VEX_ROTATION_MASS_KG,
        CadSensorKind::Radio => VEX_RADIO_MASS_KG,
    }
}

pub const fn sensor_bus_current_a(kind: &SensorKind) -> f64 {
    match kind {
        SensorKind::Imu => VEX_IMU_CURRENT_A,
        SensorKind::Distance => VEX_DISTANCE_CURRENT_A,
        SensorKind::Rotation { .. } => VEX_ROTATION_CURRENT_A,
        SensorKind::Radio => VEX_RADIO_CURRENT_A,
    }
}
