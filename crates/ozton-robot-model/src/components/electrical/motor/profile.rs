use super::*;
use crate::{PhysicsParams, engineering::brain};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MotorProfile {
    pub torque_scale: f64,
    pub speed_scale: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub smart_cable_m: Option<f64>,
    /// Fitted or measured total path resistance takes precedence over a cable estimate.
    pub series_resistance_ohm: f64,
    /// Installed shaft loss in equivalent amps, including its share of bearing drag.
    /// Omit to use catalog no-load current.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub friction_current_a: Option<f64>,
    /// Additional measured time constant of the installed velocity loop, in seconds.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub velocity_response_s: Option<f64>,
    pub rotor_inertia_kg_m2: Option<f64>,
    pub initial_temperature_c: Option<f64>,
    pub heat_capacity_j_per_c: Option<f64>,
    pub thermal_resistance_c_per_w: Option<f64>,
}
impl Default for MotorProfile {
    fn default() -> Self {
        Self {
            torque_scale: 1.,
            speed_scale: 1.,
            smart_cable_m: None,
            series_resistance_ohm: 0.,
            friction_current_a: None,
            velocity_response_s: None,
            rotor_inertia_kg_m2: None,
            initial_temperature_c: None,
            heat_capacity_j_per_c: None,
            thermal_resistance_c_per_w: None,
        }
    }
}
impl MotorProfile {
    /// Effective inertia at the cartridge output shaft.
    pub fn rotor_inertia(self, gearset: MotorGearset) -> f64 {
        self.rotor_inertia_kg_m2
            .unwrap_or_else(|| gearset.output_inertia_kg_m2())
    }

    pub fn path_resistance_ohm(self) -> f64 {
        if self.series_resistance_ohm > 0. {
            return self.series_resistance_ohm;
        }
        self.smart_cable_m.map_or(0., |length| {
            brain::EFUSE_OHM + brain::CONTACTS_OHM + length * brain::CABLE_LOOP_OHM_PER_M
        })
    }

    pub(crate) fn valid(self) -> bool {
        let positive = |x: f64| x.is_finite() && x > 0.;
        positive(self.torque_scale)
            && positive(self.speed_scale)
            && self.smart_cable_m.is_none_or(positive)
            && self.series_resistance_ohm.is_finite()
            && self.series_resistance_ohm >= 0.
            && self
                .initial_temperature_c
                .is_none_or(|v| (-273.15..=MOTOR_MAX_TEMP_C).contains(&v))
            && self
                .friction_current_a
                .is_none_or(|a| a.is_finite() && a >= 0.)
            && self.rotor_inertia_kg_m2.is_none_or(positive)
            && self.velocity_response_s.is_none_or(positive)
            && self.heat_capacity_j_per_c.is_none_or(positive)
            && self.thermal_resistance_c_per_w.is_none_or(positive)
    }
}
impl MotorState {
    pub fn rotor_inertia(&self) -> f64 {
        self.profile.rotor_inertia(self.gearset)
    }
    pub fn configure(&mut self, profile: MotorProfile, params: &PhysicsParams) {
        self.profile = profile;
        self.calibrate(params);
        if params.fidelity.thermal_simulation
            && let Some(t) = profile.initial_temperature_c
        {
            self.temperature_c = t;
        }
    }
    pub fn calibrate(&mut self, params: &PhysicsParams) {
        self.torque_scale = params.motor_torque_scale * self.profile.torque_scale;
        self.speed_scale = params.motor_speed_scale * self.profile.speed_scale;
    }
}
