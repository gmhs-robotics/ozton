//! Realistic VEX V5 Smart Battery (4S LiFePO4) voltage, discharge, thermal, and brownout model.

use core::ops::{Deref, DerefMut};

use crate::{BatteryDeviceSpec, engineering::battery, vex_specs::VEX_BATTERY_MASS_KG};
/// VEX V5 Battery component wrapping realistic 4S LiFePO4 electrochemistry and real pack mass.
#[derive(Clone, Copy, Debug)]
pub struct BatteryComponent {
    pub mass_kg: f64,
    pub state: BatteryState,
}

impl BatteryComponent {
    pub fn from_spec(spec: Option<&BatteryDeviceSpec>) -> Self {
        let model = spec.map(BatteryDeviceSpec::model).unwrap_or_default();
        Self {
            mass_kg: VEX_BATTERY_MASS_KG,
            state: BatteryState::new(model),
        }
    }
}

impl Deref for BatteryComponent {
    type Target = BatteryState;

    fn deref(&self) -> &Self::Target {
        &self.state
    }
}

impl DerefMut for BatteryComponent {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.state
    }
}

mod model {
    use serde::{Deserialize, Serialize};

    use crate::engineering::battery;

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
                capacity_wh: battery::CAPACITY_WH,
                initial_soc: battery::INITIAL_SOC,
                internal_resistance_ohm: battery::INTERNAL_RESISTANCE_OHM,
                idle_draw_a: crate::vex_specs::VEX_BRAIN_IDLE_DRAW_A,
                cutoff_v: battery::CUTOFF_V,
                ambient_temp_c: battery::AMBIENT_TEMP_C,
            }
        }
    }

    impl BatteryModelSpec {
        pub fn validate(&self) -> Result<(), crate::ModelError> {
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
            if !self.cutoff_v.is_finite() || self.cutoff_v < 0. {
                return Err("battery cutoff_v must be nonnegative and finite".into());
            }
            if !self.ambient_temp_c.is_finite() {
                return Err("battery ambient_temp_c must be finite".into());
            }
            Ok(())
        }
    }

    #[test]
    fn high_cutoff_browns_out_instead_of_rejecting_the_model() {
        let model = BatteryModelSpec {
            cutoff_v: super::ocv_for_soc(1.) + 1.,
            ..Default::default()
        };
        model.validate().unwrap();
        let mut pack = super::BatteryState::new(model);
        assert!(pack.is_dead);
        pack.recharge();
        assert!(pack.is_dead);
    }
}
pub use model::BatteryModelSpec;

/// Runtime state of a simulated VEX V5 Smart Battery.
#[derive(Clone, Copy, Debug)]
pub struct BatteryState {
    pub spec: BatteryModelSpec,
    /// State of charge in `[0.0, 1.0]`.
    pub soc: f64,
    /// Open-circuit pack voltage (V).
    pub open_circuit_v: f64,
    /// Loaded terminal voltage seen by Brain & Smart Motors (V); 0 when dead.
    pub terminal_v: f64,
    /// Total pack discharge current (A).
    pub current_a: f64,
    /// Pack temperature (C).
    pub temperature_c: f64,
    /// Cumulative chemical energy discharged (Wh).
    pub energy_used_wh: f64,
    /// True once pack is depleted or browns out below `cutoff_v`.
    pub is_dead: bool,
}

impl BatteryState {
    pub fn new(spec: BatteryModelSpec) -> Self {
        Self::at_charge(spec, spec.initial_soc.clamp(0., 1.))
    }

    fn at_charge(spec: BatteryModelSpec, soc: f64) -> Self {
        let ocv = ocv_for_soc(soc);
        let r_eff = effective_resistance(spec.internal_resistance_ohm, soc);
        let idle = spec.idle_draw_a.max(0.0);
        let v_term = (ocv - idle * r_eff).max(0.0);
        let is_dead = soc <= 0.0 || v_term < spec.cutoff_v;
        Self {
            spec,
            soc,
            open_circuit_v: ocv,
            terminal_v: if is_dead { 0.0 } else { v_term },
            current_a: if is_dead { 0.0 } else { idle },
            temperature_c: spec.ambient_temp_c,
            energy_used_wh: 0.0,
            is_dead,
        }
    }

    pub fn capacity_pct(&self) -> f64 {
        (self.soc * 100.0).clamp(0.0, 100.0)
    }

    /// A fully charged pack can still brown out under the installed idle load.
    pub fn recharge(&mut self) {
        *self = Self::at_charge(self.spec, 1.);
    }

    /// Advance battery discharge, voltage sag, self-heating, and brownout detection.
    pub fn step(&mut self, motor_current_a: f64, dt_s: f64) {
        self.step_with_fidelity(motor_current_a, dt_s, true, true);
    }

    /// Advance battery state honoring individual physical limitation toggles.
    pub fn step_with_fidelity(
        &mut self,
        motor_current_a: f64,
        dt_s: f64,
        battery_sim_enabled: bool,
        thermal_enabled: bool,
    ) {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        if !battery_sim_enabled {
            let total_a = (self.spec.idle_draw_a + motor_current_a.max(0.0))
                .clamp(0.0, battery::CURRENT_CEILING_A);
            self.soc = 1.0;
            self.open_circuit_v = battery::NOMINAL_VOLTAGE_V;
            self.terminal_v = battery::NOMINAL_VOLTAGE_V;
            self.current_a = total_a;
            self.temperature_c = self.spec.ambient_temp_c;
            self.is_dead = false;
            return;
        }
        if self.is_dead {
            self.current_a = 0.0;
            self.terminal_v = 0.0;
            if thermal_enabled {
                self.temperature_c +=
                    (self.spec.ambient_temp_c - self.temperature_c) * battery::COOLING_PER_S * dt_s;
            } else {
                self.temperature_c = self.spec.ambient_temp_c;
            }
            return;
        }

        let total_a = (self.spec.idle_draw_a + motor_current_a.max(0.0))
            .clamp(0.0, battery::CURRENT_CEILING_A);
        let ocv = ocv_for_soc(self.soc);
        let r_eff = effective_resistance(self.spec.internal_resistance_ohm, self.soc);
        let v_term = (ocv - total_a * r_eff).max(0.0);

        let d_wh = (ocv * total_a) * (dt_s / 3600.0);
        self.energy_used_wh += d_wh;
        self.soc = (self.soc - d_wh / self.spec.capacity_wh.max(1e-6)).clamp(0.0, 1.0);
        self.open_circuit_v = ocv_for_soc(self.soc);

        if thermal_enabled {
            let heat_rate_c_per_s = total_a * total_a * r_eff * battery::HEATING_C_PER_J;
            let cool_rate_c_per_s =
                (self.temperature_c - self.spec.ambient_temp_c) * battery::COOLING_PER_S;
            self.temperature_c = (self.temperature_c
                + (heat_rate_c_per_s - cool_rate_c_per_s) * dt_s)
                .clamp(-10.0, 75.0);
        } else {
            self.temperature_c = self.spec.ambient_temp_c;
        }

        let next_r = effective_resistance(self.spec.internal_resistance_ohm, self.soc);
        let next_v = (self.open_circuit_v - total_a * next_r).max(0.0);
        if self.soc <= 0.0 || v_term < self.spec.cutoff_v || next_v < self.spec.cutoff_v {
            self.is_dead = true;
            self.terminal_v = 0.0;
            self.current_a = 0.0;
        } else {
            self.terminal_v = next_v;
            self.current_a = total_a;
        }
    }
}

/// 4S LiFePO4 open-circuit discharge curve (flat 12.8 V plateau, steep knee below 15%).
fn ocv_for_soc(soc: f64) -> f64 {
    let curve = battery::OPEN_CIRCUIT_CURVE;
    let s = soc.clamp(0.0, 1.0);
    for pair in curve.windows(2) {
        let [s0, v0] = pair[0];
        let [s1, v1] = pair[1];
        if s <= s1 {
            let t = ((s - s0) / (s1 - s0).max(1e-9)).clamp(0.0, 1.0);
            return v0 + t * (v1 - v0);
        }
    }
    curve[curve.len() - 1][1]
}

/// Internal resistance rises sharply in the lower discharge knee.
fn effective_resistance(base_ohm: f64, soc: f64) -> f64 {
    let knee = ((battery::RESISTANCE_KNEE_SOC - soc.clamp(0.0, 1.0)).max(0.0))
        / battery::RESISTANCE_KNEE_SOC;
    base_ohm.max(0.0) * (1.0 + battery::RESISTANCE_KNEE_GAIN * knee * knee)
}

impl BatteryComponent {
    pub(crate) fn apply_fit(
        robot: &mut crate::SimRobotSpec,
        calibration: &ozton_robot::calibration::Calibration,
    ) {
        if let Some(resistance) = calibration.battery_resistance_ohm {
            robot
                .battery
                .get_or_insert_default()
                .model
                .internal_resistance_ohm = resistance;
        }
    }
    pub(crate) fn perturb(
        robot: &mut crate::SimRobotSpec,
        sample: crate::components::Perturbation,
    ) {
        robot
            .battery
            .get_or_insert_default()
            .model
            .internal_resistance_ohm *= sample.battery_resistance_scale;
    }
}
