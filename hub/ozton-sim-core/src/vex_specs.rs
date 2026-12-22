//! Authoritative physical mass, electrical load, and engineering material density specifications
//! for VEX V5 hardware components and standard robotics materials.
//!
//! Used by both `ozton-sim-onshape` (hybrid real VEX + aluminum/steel/plastic + custom Onshape
//! mass calculation) and `ozton-sim-core` (first-class component models for Brain, Battery,
//! Motors, Wheels, and Sensors).

use serde::{Deserialize, Serialize};

use crate::{
    motor::MotorGearset,
    spec::{CadSensorKind, GearSeries, SensorKind, WheelSurfaceKind},
};

/// Official VEX V5 Robot Brain (276-4810) mass in kg (~0.84 lbs).
pub const VEX_BRAIN_MASS_KG: f64 = 0.380;
/// Idle VEX V5 Brain + LCD + Radio current draw in Amps.
pub const VEX_BRAIN_IDLE_DRAW_A: f64 = 0.45;

/// Official VEX V5 Robot Battery LiFePO4 (276-4811) mass in kg (~0.91 lbs).
pub const VEX_BATTERY_MASS_KG: f64 = 0.415;

/// Official VEX V5 Smart Motor 11W (276-4840) mass in kg (~0.34 lbs).
pub const VEX_MOTOR_11W_MASS_KG: f64 = 0.155;
/// Official VEX V5 Smart Motor 5.5W (276-4842 / 276-7040) mass in kg (~0.21 lbs).
pub const VEX_MOTOR_5_5W_MASS_KG: f64 = 0.095;

/// Official VEX V5 Smart Sensor masses (kg) and nominal Smart Port bus currents (A).
pub const VEX_IMU_MASS_KG: f64 = 0.026;
pub const VEX_IMU_CURRENT_A: f64 = 0.035;
pub const VEX_DISTANCE_MASS_KG: f64 = 0.025;
pub const VEX_DISTANCE_CURRENT_A: f64 = 0.030;
pub const VEX_ROTATION_MASS_KG: f64 = 0.024;
pub const VEX_ROTATION_CURRENT_A: f64 = 0.025;
pub use crate::components::electrical::radio::{VEX_RADIO_CURRENT_A, VEX_RADIO_MASS_KG};

/// Engineering material densities (kg/m^3) for real volume-based mass calculation.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MaterialKind {
    /// 6061-T6 Aluminum (VEX C-channels, angles, standoffs, plates): 2700 kg/m^3.
    Aluminum6061,
    /// Carbon / alloy steel (VEX HS & LS shafts, screws, nuts, washers, steel plates): 7850 kg/m^3.
    Steel,
    /// 304/316 Stainless steel: 8000 kg/m^3.
    StainlessSteel,
    /// Die-cast zinc (metal gear inserts): 7140 kg/m^3.
    Zinc,
    /// C360 Brass: 8500 kg/m^3.
    Brass,
    /// Grade 5 Titanium: 4500 kg/m^3.
    Titanium,
    /// Acetal / Delrin (VEX HS & LS spur gears, bearing flats, shaft adapters): 1410 kg/m^3.
    AcetalDelrin,
    /// Polycarbonate / Lexan: 1200 kg/m^3.
    #[default]
    Polycarbonate,
    /// Nylon 6/6 (VEX spacers, nylock inserts): 1140 kg/m^3.
    Nylon,
    /// 3D-printed PLA (typical high-infill robotics part): 1240 kg/m^3.
    Pla,
    /// 3D-printed PETG: 1270 kg/m^3.
    Petg,
    /// ABS plastic: 1050 kg/m^3.
    Abs,
    /// Carbon fiber reinforced composite: 1600 kg/m^3.
    CarbonFiber,
    /// Rubber / TPU / silicone tread & rollers: 1150 kg/m^3.
    RubberTpu,
}

impl MaterialKind {
    pub const fn density_kg_m3(self) -> f64 {
        match self {
            Self::Aluminum6061 => 2700.0,
            Self::Steel => 7850.0,
            Self::StainlessSteel => 8000.0,
            Self::Zinc => 7140.0,
            Self::Brass => 8500.0,
            Self::Titanium => 4500.0,
            Self::AcetalDelrin => 1410.0,
            Self::Polycarbonate => 1200.0,
            Self::Nylon => 1140.0,
            Self::Pla => 1240.0,
            Self::Petg => 1270.0,
            Self::Abs => 1050.0,
            Self::CarbonFiber => 1600.0,
            Self::RubberTpu => 1150.0,
        }
    }
}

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

/// Transparent mass accounting stored in `constraints.json` so users can inspect exact VEX,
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

pub fn vex_wheel_mass_kg(kind: WheelSurfaceKind, radius_m: f64) -> f64 {
    let diameter_in = (radius_m * 2.0) / 0.0254;
    match kind {
        WheelSurfaceKind::Omni => {
            if diameter_in < 3.0 {
                0.072 // 2.75" Anti-Static Omni (276-8106)
            } else if diameter_in < 3.6 {
                0.093 // 3.25" Omni
            } else {
                0.116 // 4.00" Omni
            }
        }
        WheelSurfaceKind::Traction => {
            if diameter_in < 3.0 {
                0.075 // 2.75" Traction
            } else if diameter_in < 3.6 {
                0.095 // 3.25" Traction
            } else {
                0.118 // 4.00" Traction
            }
        }
    }
}

pub fn vex_gear_fallback_mass_kg(series: GearSeries, teeth: u16) -> f64 {
    let pitch_r_m = f64::from(teeth) * 0.000_529_167;
    let thickness_m = match series {
        GearSeries::HighStrength => 0.0127,
        GearSeries::LowStrength => 0.00635,
    };
    let fill = 0.62;
    (core::f64::consts::PI
        * pitch_r_m
        * pitch_r_m
        * thickness_m
        * fill
        * MaterialKind::AcetalDelrin.density_kg_m3())
    .max(0.004)
}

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
