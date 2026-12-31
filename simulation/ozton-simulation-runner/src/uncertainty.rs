use ozton_simulator::{SimRng, launch::Perturbation};
use serde::{Deserialize, Serialize};

use crate::RunError;

#[derive(Clone, Copy, Debug, Serialize, Deserialize, schemars::JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct UncertaintyConfig {
    pub grip_scale: [f64; 2],
    pub battery_resistance_scale: [f64; 2],
    pub motor_friction_scale: [f64; 2],
    pub velocity_response_delta_s: [f64; 2],
    pub imu_scale_error: [f64; 2],
}

impl Default for UncertaintyConfig {
    fn default() -> Self {
        Self {
            grip_scale: [0.80, 1.10],
            battery_resistance_scale: [0.8, 1.2],
            motor_friction_scale: [0.8, 1.2],
            velocity_response_delta_s: [-0.015, 0.015],
            imu_scale_error: [-0.02, 0.02],
        }
    }
}

impl UncertaintyConfig {
    pub const JITTER_MM: f64 = 12.7;
    pub const HEADING_JITTER_DEG: f64 = 3.;

    pub fn validate(self) -> Result<(), RunError> {
        for (name, [low, high]) in [
            ("grip_scale", self.grip_scale),
            ("battery_resistance_scale", self.battery_resistance_scale),
            ("motor_friction_scale", self.motor_friction_scale),
            ("velocity_response_delta_s", self.velocity_response_delta_s),
            ("imu_scale_error", self.imu_scale_error),
        ] {
            if !low.is_finite() || !high.is_finite() || high < low {
                return Err(RunError::Sim(format!(
                    "Expected a finite, ordered {name} range"
                )));
            }
        }
        if self.grip_scale[0] < 0.
            || self.battery_resistance_scale[0] < 0.
            || self.motor_friction_scale[0] < 0.
        {
            return Err(RunError::Sim(
                "Grip, resistance and friction multipliers must be nonnegative".into(),
            ));
        }
        if self.imu_scale_error[0] <= -1. {
            return Err(RunError::Sim("IMU sensitivity must stay positive".into()));
        }
        Ok(())
    }

    pub(crate) fn sample(self, seed: u64) -> Perturbation {
        // Keep these draws independent of placement and simulated sensor streams.
        let mut random = SimRng::new(seed ^ u64::from_le_bytes(*b"physical"));
        let mut sample = |[low, high]: [f64; 2]| random.uniform(low, high);
        Perturbation {
            grip_scale: sample(self.grip_scale),
            battery_resistance_scale: sample(self.battery_resistance_scale),
            motor_friction_scale: sample(self.motor_friction_scale),
            velocity_response_delta_s: sample(self.velocity_response_delta_s),
            imu_scale_error: sample(self.imu_scale_error),
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct Trial {
    pub pair_id: usize,
    pub pose_jitter: Option<(f64, f64, f64)>,
    #[serde(flatten)]
    pub condition: Condition,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "variant", content = "overrides", rename_all = "snake_case")]
pub enum Condition {
    Nominal,
    Perturbed(Perturbation),
}

impl Trial {
    pub fn perturbed(&self) -> bool {
        matches!(self.condition, Condition::Perturbed(_))
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Readiness {
    pub graded_pairs: usize,
    pub nominal_passed: usize,
    pub perturbed_passed: usize,
    pub retained: usize,
    pub nominal_pass_rate: Option<f64>,
    pub perturbed_pass_rate: Option<f64>,
    pub retention_rate: Option<f64>,
}

impl Readiness {
    pub(crate) fn record(&mut self, nominal: bool, perturbed: bool) {
        self.graded_pairs += 1;
        self.nominal_passed += usize::from(nominal);
        self.perturbed_passed += usize::from(perturbed);
        self.retained += usize::from(nominal && perturbed);
        self.nominal_pass_rate = Some(self.nominal_passed as f64 / self.graded_pairs as f64);
        self.perturbed_pass_rate = Some(self.perturbed_passed as f64 / self.graded_pairs as f64);
        if self.nominal_passed > 0 {
            self.retention_rate = Some(self.retained as f64 / self.nominal_passed as f64);
        }
    }
}

#[test]
fn samples_stay_in_bounds_and_allow_fixed_overrides() {
    let config = UncertaintyConfig {
        velocity_response_delta_s: [0.034; 2],
        ..Default::default()
    };
    config.validate().unwrap();
    for seed in 0..512 {
        let draw = config.sample(seed);
        for (value, [min, max]) in [
            (draw.grip_scale, config.grip_scale),
            (
                draw.battery_resistance_scale,
                config.battery_resistance_scale,
            ),
            (draw.motor_friction_scale, config.motor_friction_scale),
            (
                draw.velocity_response_delta_s,
                config.velocity_response_delta_s,
            ),
            (draw.imu_scale_error, config.imu_scale_error),
        ] {
            assert!((min..=max).contains(&value));
        }
    }
}
