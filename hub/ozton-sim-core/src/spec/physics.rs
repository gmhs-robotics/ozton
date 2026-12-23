use super::*;

/// Toggleable physical limitations for trading simulation fidelity against speed or
/// isolating control algorithms from hardware degradation (e.g., disabling thermal
/// simulation during short autonomous runs).
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct SimFidelity {
    /// Model V5 motor Joule heating, convective cooling, and 55/60/65/70°C thermal throttling.
    pub thermal_simulation: bool,
    /// Model V5 4S LiFePO4 voltage sag, depletion, self-heating, and undervoltage cutoff.
    pub battery_simulation: bool,
    /// Model Stribeck tire/omniwheel longitudinal slip & traction dropoff.
    pub wheel_slip: bool,
    /// Inject configured Gaussian noise into IMU and distance sensors.
    pub sensor_noise: bool,
    /// Enforce V5 motor current limits.
    pub motor_current_limit: bool,
    /// Model rolling resistance, aerodynamic/carpet viscous drag, and bearing stiction.
    pub drag_and_stiction: bool,
}

impl Default for SimFidelity {
    fn default() -> Self {
        Self::realistic()
    }
}

impl SimFidelity {
    pub const fn realistic() -> Self {
        Self {
            thermal_simulation: true,
            battery_simulation: true,
            wheel_slip: true,
            sensor_noise: true,
            motor_current_limit: true,
            drag_and_stiction: true,
        }
    }

    pub const fn fast_auton() -> Self {
        Self {
            thermal_simulation: false,
            battery_simulation: false,
            wheel_slip: true,
            sensor_noise: true,
            motor_current_limit: true,
            drag_and_stiction: true,
        }
    }
}

/// Calibratable physical & omniwheel roller contact parameters for a simulated VEX drivetrain.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PhysicsParams {
    pub mass_kg: f64,
    /// Center of mass offset `[right, forward, up]` in drivetrain origin frame (m).
    pub com_offset_m: [f64; 3],
    /// Principal moments of inertia `[ixx, iyy, izz]` about CoM (kg*m^2).
    pub inertia_diag_kg_m2: [f64; 3],
    /// Peak longitudinal tire/omni traction coefficient on EVA foam tiles.
    pub mu_long_peak: f64,
    /// Kinetic longitudinal sliding friction coefficient.
    pub mu_long_slide: f64,
    /// Lateral friction coefficient along free-spinning omniwheel rollers on EVA foam tiles.
    pub mu_lat_omni: f64,
    /// Lateral viscous bearing damping along omniwheel rollers (N / (m/s) per wheel).
    pub roller_viscous_drag: f64,
    /// Lateral friction coefficient for high-grip traction wheels.
    pub mu_lat_traction: f64,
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

impl Default for PhysicsParams {
    fn default() -> Self {
        Self {
            mass_kg: 12.0 * LBS_TO_KG,
            com_offset_m: [0.0, 0.0, 0.06],
            inertia_diag_kg_m2: [0.08, 0.10, 0.14],
            mu_long_peak: wheels::DEFAULT_PEAK_GRIP,
            mu_long_slide: wheels::DEFAULT_SLIDING_GRIP,
            mu_lat_omni: omni::DEFAULT_RESISTANCE,
            roller_viscous_drag: omni::DEFAULT_VISCOUS_DRAG,
            mu_lat_traction: traction::DEFAULT_GRIP,
            rolling_resistance_coeff: wheels::DEFAULT_ROLLING_RESISTANCE,
            viscous_lin_drag: 0.25,
            viscous_yaw_drag: 0.12,
            contact_scrub_radius_m: 0.0025,
            transmission_efficiency: 0.90,
            bearing_stiction_nm: 0.008,
            shaft_inertia_kg_m2: 0.0010,
            motor_torque_scale: 1.0,
            motor_speed_scale: 1.0,
            restitution: 0.10,
            imu_gyro_noise_dps: 0.0,
            distance_noise_m: 0.0,
            fidelity: SimFidelity::default(),
        }
    }
}
