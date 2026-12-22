//! Approximate heating and cooling with discrete V5 current limits.
use super::*;

impl MotorState {
    /// Reset motor temperature back to ambient.
    pub fn cool_down(&mut self) {
        self.temperature_c = MOTOR_AMBIENT_TEMP_C;
    }

    /// VEXos Smart Motor thermal protection level (`0` = nominal, `1` = 55°C / 50%,
    /// `2` = 60°C / 25%, `3` = 65°C / 12.5%, `4` = 70°C+ / 0% thermal shutdown).
    pub fn thermal_level(&self) -> u8 {
        if self.temperature_c >= 70.0 {
            4
        } else if self.temperature_c >= 65.0 {
            3
        } else if self.temperature_c >= 60.0 {
            2
        } else if self.temperature_c >= 55.0 {
            1
        } else {
            0
        }
    }

    /// VEXos stepped current-limit multiplier for the current motor temperature.
    pub fn thermal_current_scale(&self) -> f64 {
        match self.thermal_level() {
            0 => 1.0,
            1 => 0.50,
            2 => 0.25,
            3 => 0.125,
            _ => 0.0,
        }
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
        let v_nominal = self.gearset.nominal_voltage_v();
        let i_stall_unconstrained = self.gearset.rated_current_a() * STALL_CURRENT_RATIO;
        let r_arm = v_nominal / i_stall_unconstrained;
        // Approximate stator/H-bridge thermal RC network for VEX V5 11W & 5.5W EXP enclosures:
        // ~70-85s continuous 2.5A stall from 25°C to Level 1 (55°C), ~3 min passive cooling tau.
        let (c_th_j_per_c, r_th_c_per_w, heat_fraction) = if self.gearset.is_exp() {
            (10.0, 17.0, 0.48)
        } else {
            (16.0, 12.0, 0.42)
        };
        let p_heat_w = self.current_a * self.current_a * r_arm * heat_fraction;
        let p_cool_w = (self.temperature_c - MOTOR_AMBIENT_TEMP_C) / r_th_c_per_w;
        let d_temp = ((p_heat_w - p_cool_w) / c_th_j_per_c) * dt;
        self.temperature_c =
            (self.temperature_c + d_temp).clamp(MOTOR_AMBIENT_TEMP_C - 2.0, MOTOR_MAX_TEMP_C);
    }

    pub fn over_temp_flag(&self) -> bool {
        self.is_thermally_throttled()
    }

    pub fn current_limit_flag(&self) -> bool {
        let effective_limit = self.effective_current_limit_a;
        self.is_thermally_shutdown()
            || (self.current_a > 0.0
                && effective_limit > 0.0
                && self.current_a >= effective_limit * 0.98)
    }
}
