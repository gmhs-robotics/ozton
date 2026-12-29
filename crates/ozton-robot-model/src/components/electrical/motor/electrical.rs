use super::{MotorGearset, MotorState, cartridge::Curve};
use crate::engineering::{exp_motor as exp, v5_motor as v5};

impl MotorGearset {
    pub fn nominal_emf_v_per_rpm(self) -> f64 {
        let rpm = match self.model().curve {
            Curve::Exp => exp::FREE_RPM,
            Curve::V5 => {
                let red_zero_current_rpm = v5::STALL_A / v5::RED_CURRENT_SLOPE_A_PER_RPM;
                red_zero_current_rpm * (self.max_rpm() / Self::Red.max_rpm())
            }
        };
        self.nominal_voltage_v() / rpm
    }

    pub fn armature_resistance_ohm(self) -> f64 {
        self.model().resistance_ohm
    }
}

impl MotorState {
    fn no_load_current_a(&self) -> f64 {
        self.gearset.model().free_current_a
    }

    fn electrical_free_speed_rpm(&self) -> f64 {
        let rpm = self.gearset.nominal_voltage_v() / self.gearset.nominal_emf_v_per_rpm();
        (rpm * self.speed_scale).max(1.)
    }

    pub(super) fn back_emf_volts_per_rpm(&self) -> f64 {
        self.gearset.nominal_voltage_v() / self.electrical_free_speed_rpm()
    }

    pub(super) fn armature_resistance_ohm(&self) -> f64 {
        self.gearset.armature_resistance_ohm()
    }

    pub(super) fn circuit_resistance_ohm(&self) -> f64 {
        self.armature_resistance_ohm() + self.profile.series_resistance_ohm
    }

    pub(super) fn torque_per_amp(&self) -> f64 {
        self.stall_torque_nm() / (self.gearset.rated_current_a() - self.no_load_current_a())
    }

    /// A measured or authored installed loss already includes the bearings.
    pub fn has_installed_friction(&self) -> bool {
        self.profile.friction_current_a.is_some()
    }

    /// Coulomb limit for the mechanical solver, even with the bridge open.
    pub fn friction_torque_nm(&self) -> f64 {
        self.profile
            .friction_current_a
            .unwrap_or_else(|| self.no_load_current_a())
            * self.torque_per_amp()
    }

    // Only EXP has a measured, speed-dependent motoring cap. Braking is independent.
    pub(super) fn motoring_limit_a(&self, rpm: f64) -> Option<f64> {
        match self.gearset.model().curve {
            Curve::V5 => None,
            Curve::Exp => {
                let fraction = (rpm.abs() / (exp::KNEE_RPM * self.speed_scale)).min(1.);
                let torque = exp::STALL_NM + fraction * (exp::KNEE_NM - exp::STALL_NM);
                Some(torque / exp::STALL_TORQUE_NM * exp::RATED_CURRENT_A)
            }
        }
    }
}
