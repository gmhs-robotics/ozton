use super::*;
use crate::engineering::chassis;

/// Rapier solver substeps per collision update.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SolverQuality {
    Low,
    Medium,
    #[default]
    Standard,
    High,
    Ultra,
    Passes(std::num::NonZeroU8),
}

impl SolverQuality {
    pub const ALL: [Self; 5] = [
        Self::Low,
        Self::Medium,
        Self::Standard,
        Self::High,
        Self::Ultra,
    ];

    pub fn from_passes(passes: u8) -> Option<Self> {
        let n = std::num::NonZeroU8::new(passes)?;
        Some(
            Self::ALL
                .into_iter()
                .find(|q| q.iterations() == usize::from(passes))
                .unwrap_or(Self::Passes(n)),
        )
    }

    pub const fn iterations(self) -> usize {
        match self {
            Self::Low => 4,
            Self::Medium => 6,
            Self::Standard => 8,
            Self::High => 12,
            Self::Ultra => 16,
            Self::Passes(n) => n.get() as usize,
        }
    }
}

/// Toggleable physical limitations for trading simulation fidelity against speed or
/// isolating control algorithms from hardware degradation (e.g., disabling thermal
/// simulation during short autonomous runs).
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct SimFidelity {
    /// Use an adaptive 250–1000 Hz contact solve and coarser flexible spans. The SDK and motors stay at 1 kHz.
    pub fast_dynamics: bool,
    pub solver_quality: SolverQuality,
    pub chain_tension: bool,
    pub link_collisions: bool,
    pub contact_clustering: bool,
    pub contact_recycling: bool,
    pub warmstart_joints: bool,
    pub extra_contact_pass: bool,
    pub extra_stabilization: bool,
    /// Track individual roller speeds on omniwheels with roller geometry.
    pub roller_inertia: bool,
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
            fast_dynamics: false,
            solver_quality: SolverQuality::Standard,
            chain_tension: true,
            link_collisions: false,
            contact_clustering: true,
            contact_recycling: true,
            warmstart_joints: false,
            extra_contact_pass: false,
            extra_stabilization: false,
            roller_inertia: true,
            thermal_simulation: true,
            battery_simulation: true,
            wheel_slip: true,
            sensor_noise: true,
            motor_current_limit: true,
            drag_and_stiction: true,
        }
    }

    /// Minimum number of world contact updates per simulated second.
    pub const fn contact_hz(self) -> usize {
        if self.fast_dynamics { 250 } else { 1000 }
    }

    /// Each turn and attachment is retained when lowering the span resolution.
    pub const fn band_segments(self) -> usize {
        if self.fast_dynamics { 6 } else { 12 }
    }

    /// Interactive practice with the full motor, battery and sensor models.
    pub const fn driving() -> Self {
        Self {
            fast_dynamics: true,
            // Settle the load across both edges of a face before advancing
            // the longer Driving substep. No extra collision detection.
            extra_contact_pass: true,
            solver_quality: SolverQuality::Passes(std::num::NonZeroU8::new(10).unwrap()),
            ..Self::realistic()
        }
    }

    /// Respect custom robot settings when choosing a practice default.
    pub fn for_driver(self) -> Self {
        if self == Self::realistic() {
            Self::driving()
        } else {
            self
        }
    }

    pub const fn fast_auton() -> Self {
        Self {
            chain_tension: false,
            roller_inertia: false,
            thermal_simulation: false,
            battery_simulation: false,
            ..Self::driving()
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
