//! Monotone integration presets shared by the Hub, SDK and batch runner.
use super::*;

#[derive(Clone, Copy, Debug, Default, Hash, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PhysicsQuality {
    #[serde(alias = "driving", alias = "quick")]
    Performance,
    Low,
    #[default]
    #[serde(alias = "standard", alias = "medium")]
    Realtime,
    High,
    Ultra,
}

impl PhysicsQuality {
    pub const ALL: [Self; 5] = [
        Self::Performance,
        Self::Low,
        Self::Realtime,
        Self::High,
        Self::Ultra,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::Performance => "Performance",
            Self::Low => "Low",
            Self::Realtime => "Realtime",
            Self::High => "High",
            Self::Ultra => "Ultra",
        }
    }

    pub const fn resolution(self) -> PhysicsResolution {
        use PhysicsDetail::*;
        let (contacts, bands, solver) = match self {
            Self::Performance => (Low, Medium, Low),
            Self::Low => (Low, Medium, Medium),
            Self::Realtime => (Medium, Medium, Low),
            Self::High => (High, High, Medium),
            Self::Ultra => (Ultra, Ultra, High),
        };
        PhysicsResolution {
            contacts,
            bands,
            solver,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PhysicsDetail {
    Low,
    Medium,
    High,
    Ultra,
}

impl PhysicsDetail {
    pub const ALL: [Self; 4] = [Self::Low, Self::Medium, Self::High, Self::Ultra];

    /// Whole 1 ms device ticks between Rapier updates.
    pub const fn interval_ms(self) -> usize {
        [4, 3, 2, 1][self as usize]
    }

    pub const fn band_segments(self) -> usize {
        [6, 8, 10, 12][self as usize]
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct PhysicsResolution {
    pub contacts: PhysicsDetail,
    pub bands: PhysicsDetail,
    pub solver: PhysicsDetail,
}

impl PhysicsResolution {
    pub fn solver_iterations(self) -> usize {
        // Preserve at least nine Rapier substeps and keep each at or below
        // 400 µs, including when mixing coarse timing with fine geometry.
        let minimum = (self.contacts.interval_ms() * 1000).div_ceil(400).max(9);
        minimum + [0, 2, 4, 8][self.solver as usize]
    }
}

/// The physical models stay enabled at every resolution. Individual overrides
/// are for controlled experiments, independent of integration quality.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct SimFidelity {
    #[serde(alias = "solver_quality", deserialize_with = "read_quality")]
    pub quality: PhysicsQuality,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub resolution: Option<PhysicsResolution>,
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
            quality: PhysicsQuality::Realtime,
            resolution: None,
            thermal_simulation: true,
            battery_simulation: true,
            wheel_slip: true,
            sensor_noise: true,
            motor_current_limit: true,
            drag_and_stiction: true,
        }
    }

    pub const fn performance() -> Self {
        Self {
            quality: PhysicsQuality::Performance,
            ..Self::realistic()
        }
    }

    pub const fn ultra() -> Self {
        Self {
            quality: PhysicsQuality::Ultra,
            ..Self::realistic()
        }
    }

    pub const fn resolution(self) -> PhysicsResolution {
        match self.resolution {
            Some(custom) => custom,
            None => self.quality.resolution(),
        }
    }

    pub const fn band_segments(self) -> usize {
        self.resolution().bands.band_segments()
    }

    pub fn models_enabled(self) -> bool {
        self.thermal_simulation
            && self.battery_simulation
            && self.wheel_slip
            && self.sensor_noise
            && self.motor_current_limit
            && self.drag_and_stiction
    }

    pub fn is_custom(self) -> bool {
        self.resolution.is_some() || !self.models_enabled()
    }

    pub fn name(self) -> &'static str {
        if self.is_custom() {
            "Custom"
        } else {
            self.quality.name()
        }
    }

    pub fn set_quality(&mut self, preset: PhysicsQuality) {
        self.quality = preset;
        self.resolution = None;
    }
}

// Legacy solver settings used either a name or a pass count. Keep them
// distinct from the new presets, which also select timing and band detail.
#[derive(Deserialize)]
#[serde(untagged)]
enum SavedQuality {
    Named(PhysicsQuality),
    Passes { passes: std::num::NonZeroU8 },
}

fn read_quality<'de, D: serde::Deserializer<'de>>(d: D) -> Result<PhysicsQuality, D::Error> {
    Ok(match SavedQuality::deserialize(d)? {
        SavedQuality::Named(q) => q,
        SavedQuality::Passes { passes } if passes.get() == 10 => PhysicsQuality::Performance,
        SavedQuality::Passes { .. } => PhysicsQuality::Realtime,
    })
}
