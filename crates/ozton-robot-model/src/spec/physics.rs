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
    /// Normalized dry resistance to free omniwheel roller rotation.
    #[serde(alias = "mu_lat_omni")]
    pub roller_resistance: f64,
    /// Lateral viscous bearing damping along omniwheel rollers (N / (m/s) per wheel).
    pub roller_viscous_drag: f64,
    /// Rolling resistance coefficient at wheel/foam contacts (`F_rr = c_rr * F_n`).
    pub rolling_resistance_coeff: f64,
    /// Linear aerodynamic / carpet viscous damping on chassis (N / (m/s)).
    pub viscous_lin_drag: f64,
    /// Angular contact-patch viscous yaw damping (N*m / (rad/s)).
    pub viscous_yaw_drag: f64,
    /// Contact-patch foam indentation scrub torque lever arm (m).
    pub contact_scrub_radius_m: f64,
    /// Global mechanical gear transmission efficiency scale `(0, 1]`.
    pub transmission_efficiency: f64,
    /// Bearing/gear-train Coulomb stiction torque (N*m).
    pub bearing_stiction_nm: f64,
    /// Reflected gear/shaft inertia floor per coupled train (kg*m^2).
    pub shaft_inertia_kg_m2: f64,
    /// Global motor torque calibration multiplier.
    pub motor_torque_scale: f64,
    /// Global motor free-speed calibration multiplier.
    pub motor_speed_scale: f64,
    /// Rigid-body structural collision restitution.
    pub restitution: f64,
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
            roller_resistance: omni::DEFAULT_RESISTANCE,
            roller_viscous_drag: omni::DEFAULT_VISCOUS_DRAG,
            rolling_resistance_coeff: wheels::DEFAULT_ROLLING_RESISTANCE,
            viscous_lin_drag: chassis::VISCOUS_LIN_DRAG,
            viscous_yaw_drag: chassis::VISCOUS_YAW_DRAG,
            contact_scrub_radius_m: chassis::CONTACT_SCRUB_RADIUS_M,
            transmission_efficiency: chassis::TRANSMISSION_EFFICIENCY,
            bearing_stiction_nm: chassis::BEARING_STICTION_NM,
            shaft_inertia_kg_m2: chassis::SHAFT_INERTIA_KG_M2,
            motor_torque_scale: chassis::MOTOR_TORQUE_SCALE,
            motor_speed_scale: chassis::MOTOR_SPEED_SCALE,
            restitution: chassis::RESTITUTION,
            imu_gyro_noise_dps: chassis::IMU_GYRO_NOISE_DPS,
            distance_noise_m: chassis::DISTANCE_NOISE_M,
            fidelity: SimFidelity::default(),
        }
    }
}
