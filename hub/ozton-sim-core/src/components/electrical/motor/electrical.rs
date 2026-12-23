use super::*;
use crate::engineering::motor;

// Red cartridge points digitized from VEX's torque and current curves:
// https://www.vexforum.com/t/v5-smart-motor-estimating-performance-parameters/135200
const V5_STALL_A: f64 = motor::V5_STALL_A;
const V5_RED_CURRENT_SLOPE_A_PER_RPM: f64 = motor::V5_RED_CURRENT_SLOPE_A_PER_RPM;
const V5_FREE_A: f64 = motor::V5_FREE_A;

// 5.5 W full-drive torque anchors from the independent flywheel plot:
// https://www.vexforum.com/t/11w-5-5w-v5-motor-torque-speed-curves-based-on-real-world-data/145625
const EXP_STALL_NM: f64 = motor::EXP_STALL_NM;
const EXP_KNEE_RPM: f64 = motor::EXP_KNEE_RPM;
const EXP_KNEE_NM: f64 = motor::EXP_KNEE_NM;
const EXP_FREE_RPM: f64 = motor::EXP_FREE_RPM;

impl MotorState {
    fn no_load_current_a(&self) -> f64 {
        if self.gearset.is_exp() { 0. } else { V5_FREE_A }
    }

    fn electrical_free_speed_rpm(&self) -> f64 {
        let rpm = if self.gearset.is_exp() {
            EXP_FREE_RPM
        } else {
            let red_zero_current_rpm = V5_STALL_A / V5_RED_CURRENT_SLOPE_A_PER_RPM;
            red_zero_current_rpm * (self.gearset.max_rpm() / MotorGearset::Red.max_rpm())
        };
        (rpm * self.speed_scale).max(1.)
    }

    pub(super) fn back_emf_volts_per_rpm(&self) -> f64 {
        self.gearset.nominal_voltage_v() / self.electrical_free_speed_rpm()
    }

    pub(super) fn armature_resistance_ohm(&self) -> f64 {
        let stall_a = if self.gearset.is_exp() {
            // The measured knee and free speed determine the effective voltage-model slope.
            let knee_a =
                EXP_KNEE_NM / self.gearset.stall_torque_nm() * self.gearset.rated_current_a();
            knee_a / (1. - EXP_KNEE_RPM / EXP_FREE_RPM)
        } else {
            V5_STALL_A
        };
        self.gearset.nominal_voltage_v() / stall_a
    }

    pub(super) fn circuit_resistance_ohm(&self) -> f64 {
        self.armature_resistance_ohm() + self.profile.series_resistance_ohm
    }

    pub(super) fn torque_per_amp(&self) -> f64 {
        self.stall_torque_nm() / (self.gearset.rated_current_a() - self.no_load_current_a())
    }

    pub(super) fn shaft_torque(&self, current: f64) -> f64 {
        let loss = self.no_load_current_a();
        (current - current.clamp(-loss, loss)) * self.torque_per_amp()
    }

    pub(super) fn exp_motoring_limit_a(&self, rpm: f64) -> f64 {
        let fraction = (rpm.abs() / (EXP_KNEE_RPM * self.speed_scale)).min(1.);
        let torque = EXP_STALL_NM + fraction * (EXP_KNEE_NM - EXP_STALL_NM);
        torque / self.gearset.stall_torque_nm() * self.gearset.rated_current_a()
    }
}
