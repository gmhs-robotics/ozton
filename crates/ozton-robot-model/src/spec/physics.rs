use super::*;
use crate::engineering::chassis;

/// Calibratable physical & omniwheel roller contact parameters for a simulated VEX drivetrain.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PhysicsParams {
    pub mass_kg: f64,
    /// Center of mass offset `[right, forward, up]` in drivetrain origin frame (m).
    pub com_offset_m: [f64; 3],
    /// Principal moments of inertia `[ixx, iyy, izz]` about CoM (kg*m^2).
    pub inertia_diag_kg_m2: [f64; 3],
    /// Multiplier for tire friction against EVA foam.
    pub tire_grip_scale: f64,
    /// Scale the roller bearing losses together when a lateral pull is measured.
    pub omni_lateral_scale: f64,
    /// Rolling resistance coefficient at wheel/foam contacts.
    pub rolling_resistance_coeff: f64,
    /// Global motor torque calibration multiplier.
    pub motor_torque_scale: f64,
    /// Global motor free-speed calibration multiplier.
    pub motor_speed_scale: f64,
    /// Fractional response error of an uncharacterized gyroscope.
    pub imu_scale_error: f64,
    /// IMU gyro Gaussian noise standard deviation (deg/s). 0 = deterministic.
    pub imu_gyro_noise_dps: f64,
    /// Distance sensor Gaussian noise standard deviation (m). 0 = deterministic.
    pub distance_noise_m: f64,
    /// Toggleable physical limitations (thermal, battery sag, slip, noise, current limits, drag).
    #[serde(default)]
    pub fidelity: SimFidelity,
}

impl PhysicsParams {
    /// Keep the loaded body's mass properties and the session's fidelity.
    pub fn with_live_tuning(self, tuning: Self) -> Self {
        Self {
            mass_kg: self.mass_kg,
            com_offset_m: self.com_offset_m,
            inertia_diag_kg_m2: self.inertia_diag_kg_m2,
            fidelity: self.fidelity,
            ..tuning
        }
    }
}

impl Default for PhysicsParams {
    fn default() -> Self {
        Self {
            mass_kg: chassis::MASS_KG,
            com_offset_m: chassis::COM_OFFSET_M,
            inertia_diag_kg_m2: chassis::INERTIA_DIAG_KG_M2,
            tire_grip_scale: 1.,
            omni_lateral_scale: 1.,
            rolling_resistance_coeff: wheels::DEFAULT_ROLLING_RESISTANCE,
            motor_torque_scale: chassis::MOTOR_TORQUE_SCALE,
            motor_speed_scale: chassis::MOTOR_SPEED_SCALE,
            imu_scale_error: 0.,
            imu_gyro_noise_dps: chassis::IMU_GYRO_NOISE_DPS,
            distance_noise_m: chassis::DISTANCE_NOISE_M,
            fidelity: SimFidelity::default(),
        }
    }
}
