//! Approximate heating and cooling with discrete V5 current limits.
use super::*;
use crate::engineering::motor;

impl MotorState {
    /// Reset motor temperature back to ambient.
    pub fn cool_down(&mut self) {
        self.temperature_c = MOTOR_AMBIENT_TEMP_C;
    }

    /// VEXos Smart Motor thermal protection level (`0` = nominal, `1` = 55°C / 50%,
    /// `2` = 60°C / 25%, `3` = 65°C / 12.5%, `4` = 70°C+ / 0% thermal shutdown).
    pub fn thermal_level(&self) -> u8 {
        motor::THERMAL_THRESHOLDS_C
            .iter()
            .rposition(|&threshold| self.temperature_c >= threshold)
            .map_or(0, |index| index as u8 + 1)
    }

    /// VEXos stepped current-limit multiplier for the current motor temperature.
    pub fn thermal_current_scale(&self) -> f64 {
        motor::THERMAL_CURRENT_SCALES[usize::from(self.thermal_level())]
    }

    pub fn is_thermally_throttled(&self) -> bool {
        self.thermal_level() >= 1
    }

    pub fn is_thermally_shutdown(&self) -> bool {
        self.thermal_level() >= 4
    }

    /// Integrate motor copper Joule heating and passive convective cooling.
    /// Runs on every physics step (including Off/Disabled/Brake/Hold) so motors cool
    /// when idle and heat up when stalling or holding a heavy load.
    pub(super) fn step_thermal(&mut self, dt: f64, thermal_enabled: bool) {
        if !thermal_enabled {
            self.temperature_c = MOTOR_AMBIENT_TEMP_C;
            return;
        }
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let r_arm = self.armature_resistance_ohm();
        // Approximate stator/H-bridge thermal RC network for VEX V5 11W & 5.5W EXP enclosures:
        // ~70-85s continuous 2.5A stall from 25°C to Level 1 (55°C), ~3 min passive cooling tau.
        let [c_th_j_per_c, r_th_c_per_w, heat_fraction] = if self.gearset.is_exp() {
            motor::EXP_THERMAL_MODEL
        } else {
            motor::V5_THERMAL_MODEL
        };
        let c_th_j_per_c = self.profile.heat_capacity_j_per_c.unwrap_or(c_th_j_per_c);
        let r_th_c_per_w = self
            .profile
            .thermal_resistance_c_per_w
            .unwrap_or(r_th_c_per_w);
        let p_heat_w = self.current_a * self.current_a * r_arm * heat_fraction;
        let equilibrium = MOTOR_AMBIENT_TEMP_C + p_heat_w * r_th_c_per_w;
        // Bound the Euler step at thermal equilibrium even for a small measured heat capacity.
        let fraction = (dt / (c_th_j_per_c * r_th_c_per_w)).min(1.0);
        self.temperature_c = (self.temperature_c + fraction * (equilibrium - self.temperature_c))
            .min(MOTOR_MAX_TEMP_C);
    }

    pub fn over_temp_flag(&self) -> bool {
        self.is_thermally_throttled()
    }

    pub fn current_limit_flag(&self) -> bool {
        let effective_limit = self.effective_current_limit_a;
        self.is_thermally_shutdown()
            || (self.current_a > 0.0
                && effective_limit > 0.0
                && self.current_a >= effective_limit * motor::CURRENT_FLAG_THRESHOLD)
    }
}
