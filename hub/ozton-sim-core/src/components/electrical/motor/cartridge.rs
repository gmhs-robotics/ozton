use serde::{Deserialize, Serialize};

use crate::engineering::motor;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorGearset {
    /// Red 36:1 cartridge (100 RPM, 2.1 N*m stall, 1800 ticks/rev).
    Red,
    /// Green 18:1 cartridge (200 RPM, 1.05 N*m stall, 900 ticks/rev).
    #[default]
    Green,
    /// Blue 6:1 cartridge (600 RPM, 0.35 N*m stall, 300 ticks/rev).
    Blue,
    /// EXP 5.5W motor (200 RPM, 0.525 N*m stall, 900 ticks/rev, 8V nominal, 1.2A limit).
    Exp,
}

impl MotorGearset {
    pub fn from_robot_kind(kind: ozton_robot::MotorKind) -> Self {
        match kind {
            ozton_robot::MotorKind::Red => Self::Red,
            ozton_robot::MotorKind::Green => Self::Green,
            ozton_robot::MotorKind::Blue => Self::Blue,
            ozton_robot::MotorKind::Exp => Self::Exp,
        }
    }

    pub const fn robot_kind(self) -> ozton_robot::MotorKind {
        match self {
            Self::Red => ozton_robot::MotorKind::Red,
            Self::Green => ozton_robot::MotorKind::Green,
            Self::Blue => ozton_robot::MotorKind::Blue,
            Self::Exp => ozton_robot::MotorKind::Exp,
        }
    }

    pub const fn is_exp(self) -> bool {
        matches!(self, Self::Exp)
    }

    pub const fn max_rpm(self) -> f64 {
        match self {
            Self::Red => motor::RED_MAX_RPM,
            Self::Green | Self::Exp => motor::GREEN_EXP_MAX_RPM,
            Self::Blue => motor::BLUE_MAX_RPM,
        }
    }

    pub const fn stall_torque_nm(self) -> f64 {
        match self {
            Self::Red => motor::RED_STALL_TORQUE_NM,
            Self::Green => motor::GREEN_STALL_TORQUE_NM,
            Self::Blue => motor::BLUE_STALL_TORQUE_NM,
            Self::Exp => motor::EXP_STALL_TORQUE_NM,
        }
    }

    pub const fn nominal_voltage_v(self) -> f64 {
        match self {
            Self::Exp => motor::EXP_NOMINAL_VOLTAGE_V,
            Self::Red | Self::Green | Self::Blue => motor::RED_GREEN_BLUE_NOMINAL_VOLTAGE_V,
        }
    }

    pub const fn rated_current_a(self) -> f64 {
        match self {
            Self::Exp => motor::EXP_RATED_CURRENT_A,
            Self::Red | Self::Green | Self::Blue => motor::RED_GREEN_BLUE_RATED_CURRENT_A,
        }
    }

    pub const fn max_power_w(self) -> f64 {
        match self {
            Self::Exp => motor::EXP_MAX_POWER_W,
            Self::Red | Self::Green | Self::Blue => motor::RED_GREEN_BLUE_MAX_POWER_W,
        }
    }

    pub const fn ticks_per_rev(self) -> f64 {
        match self {
            Self::Red => motor::RED_TICKS_PER_REV,
            Self::Green | Self::Exp => motor::GREEN_EXP_TICKS_PER_REV,
            Self::Blue => motor::BLUE_TICKS_PER_REV,
        }
    }
}
