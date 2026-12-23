use serde::{Deserialize, Serialize};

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
            Self::Red => 100.0,
            Self::Green | Self::Exp => 200.0,
            Self::Blue => 600.0,
        }
    }

    pub const fn stall_torque_nm(self) -> f64 {
        match self {
            Self::Red => 2.1,
            Self::Green => 1.05,
            Self::Blue => 0.35,
            Self::Exp => 0.525,
        }
    }

    pub const fn nominal_voltage_v(self) -> f64 {
        match self {
            Self::Exp => 8.0,
            Self::Red | Self::Green | Self::Blue => 12.0,
        }
    }

    pub const fn rated_current_a(self) -> f64 {
        match self {
            Self::Exp => 1.2,
            Self::Red | Self::Green | Self::Blue => 2.5,
        }
    }

    pub const fn max_power_w(self) -> f64 {
        match self {
            Self::Exp => 5.5,
            Self::Red | Self::Green | Self::Blue => 11.0,
        }
    }

    pub const fn ticks_per_rev(self) -> f64 {
        match self {
            Self::Red => 1800.0,
            Self::Green | Self::Exp => 900.0,
            Self::Blue => 300.0,
        }
    }
}
