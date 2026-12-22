use serde::{Deserialize, Serialize};

/// Configurable parameters for a VEX V5 4S LiFePO4 Smart Battery.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct BatteryModelSpec {
    /// Usable pack energy capacity in Watt-hours (V5 battery: 12.8 V * 1.1 Ah = 14.08 Wh).
    pub capacity_wh: f64,
    /// Starting state of charge in `[0.0, 1.0]`.
    pub initial_soc: f64,
    /// Nominal internal pack + cable/connector series resistance in Ohms.
    pub internal_resistance_ohm: f64,
    /// Idle V5 Brain + LCD + Radio current draw in Amps.
    pub idle_draw_a: f64,
    /// Undervoltage brownout cutoff in Volts; reaching this kills robot power.
    pub cutoff_v: f64,
    /// Ambient cell temperature in Celsius.
    pub ambient_temp_c: f64,
}

impl Default for BatteryModelSpec {
    fn default() -> Self {
        Self {
            capacity_wh: 14.08,
            initial_soc: 1.0,
            internal_resistance_ohm: 0.065,
            idle_draw_a: 0.45,
            cutoff_v: 10.0,
            ambient_temp_c: 24.0,
        }
    }
}

impl BatteryModelSpec {
    pub fn validate(&self) -> Result<(), String> {
        if !self.capacity_wh.is_finite() || self.capacity_wh <= 0.0 {
            return Err("battery capacity_wh must be positive and finite".into());
        }
        if !self.initial_soc.is_finite() || !(0.0..=1.0).contains(&self.initial_soc) {
            return Err("battery initial_soc must be within [0.0, 1.0]".into());
        }
        if !self.internal_resistance_ohm.is_finite() || self.internal_resistance_ohm < 0.0 {
            return Err("battery internal_resistance_ohm must be non-negative".into());
        }
        if !self.idle_draw_a.is_finite() || self.idle_draw_a < 0.0 {
            return Err("battery idle_draw_a must be non-negative".into());
        }
        if !self.cutoff_v.is_finite() || self.cutoff_v < 0.0 || self.cutoff_v >= 13.0 {
            return Err("battery cutoff_v must be in [0.0, 13.0)".into());
        }
        if !self.ambient_temp_c.is_finite() {
            return Err("battery ambient_temp_c must be finite".into());
        }
        Ok(())
    }
}
