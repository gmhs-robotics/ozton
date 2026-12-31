use serde::{Deserialize, Serialize};

use crate::engineering::{blue, exp_motor as exp, green, motor, red, v5_motor as v5};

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
    /// EXP 5.5W motor (200 RPM, 0.5 N*m stall, 900 ticks/rev, 7.2V nominal, 1.2A rated).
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

    pub(super) const fn model(self) -> &'static DriveModel {
        match self {
            Self::Exp => &EXP,
            Self::Red | Self::Green | Self::Blue => &V5,
        }
    }

    pub const fn max_rpm(self) -> f64 {
        match self {
            Self::Red => red::MAX_RPM,
            Self::Green => green::MAX_RPM,
            Self::Blue => blue::MAX_RPM,
            Self::Exp => exp::MAX_RPM,
        }
    }

    pub const fn stall_torque_nm(self) -> f64 {
        match self {
            Self::Red => red::STALL_TORQUE_NM,
            Self::Green => green::STALL_TORQUE_NM,
            Self::Blue => blue::STALL_TORQUE_NM,
            Self::Exp => exp::STALL_TORQUE_NM,
        }
    }

    pub const fn nominal_voltage_v(self) -> f64 {
        self.model().voltage_v
    }
    pub const fn rated_current_a(self) -> f64 {
        self.model().rated_current_a
    }
    pub const fn stall_current_limit_a(self) -> f64 {
        motor::STALL_CURRENT_LIMIT_A
    }

    pub const fn output_inertia_kg_m2(self) -> f64 {
        if self.is_exp() {
            return exp::OUTPUT_INERTIA_KG_M2;
        }
        let ratio = blue::MAX_RPM / self.max_rpm();
        v5::BLUE_OUTPUT_INERTIA_KG_M2 * ratio * ratio
    }

    pub const fn max_power_w(self) -> f64 {
        self.model().max_power_w
    }

    pub const fn ticks_per_rev(self) -> f64 {
        match self {
            Self::Red => red::TICKS_PER_REV,
            Self::Green => green::TICKS_PER_REV,
            Self::Blue => blue::TICKS_PER_REV,
            Self::Exp => exp::TICKS_PER_REV,
        }
    }
}

pub(super) struct DriveModel {
    voltage_v: f64,
    rated_current_a: f64,
    max_power_w: f64,
    pub thermal: [f64; 3],
    pub brake_current_a: f64,
    pub hold_current_a: f64,
    pub free_current_a: f64,
    pub resistance_ohm: f64,
    pub curve: Curve,
}

pub(super) enum Curve {
    V5,
    Exp,
}

const _: () = {
    assert!(exp::KNEE_RPM < exp::FREE_RPM && exp::KNEE_NM <= exp::STALL_NM);
    assert!(v5::STALL_A > v5::FREE_A && v5::FREE_A >= 0.);
    validate_thermal_model(V5.thermal);
    validate_thermal_model(EXP.thermal);
};

const fn validate_thermal_model([capacity, resistance, fraction]: [f64; 3]) {
    assert!(capacity > 0. && resistance > 0. && fraction >= 0. && fraction <= 1.);
}

const V5: DriveModel = DriveModel {
    voltage_v: v5::NOMINAL_VOLTAGE_V,
    rated_current_a: v5::RATED_CURRENT_A,
    max_power_w: v5::MAX_POWER_W,
    thermal: v5::THERMAL_MODEL,
    brake_current_a: v5::BRAKE_CURRENT_A,
    hold_current_a: v5::HOLD_CURRENT_A,
    free_current_a: v5::FREE_A,
    resistance_ohm: v5::NOMINAL_VOLTAGE_V / v5::STALL_A,
    curve: Curve::V5,
};

// EXP's measured knee and free speed determine the effective voltage-model slope.
const EXP: DriveModel = DriveModel {
    voltage_v: exp::NOMINAL_VOLTAGE_V,
    rated_current_a: exp::RATED_CURRENT_A,
    max_power_w: exp::MAX_POWER_W,
    thermal: exp::THERMAL_MODEL,
    brake_current_a: exp::BRAKE_CURRENT_A,
    hold_current_a: exp::HOLD_CURRENT_A,
    free_current_a: 0.,
    resistance_ohm: {
        let knee_a = exp::KNEE_NM / exp::STALL_TORQUE_NM * motor::STALL_CURRENT_LIMIT_A;
        exp::NOMINAL_VOLTAGE_V / (knee_a / (1. - exp::KNEE_RPM / exp::FREE_RPM))
    },
    curve: Curve::Exp,
};
