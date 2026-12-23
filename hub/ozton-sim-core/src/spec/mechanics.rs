use super::*;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum ColliderShape {
    Box {
        half_extents_m: [f64; 3],
    },
    /// Cylinder whose local symmetry axis is Z (height along Z, circular radius in XY).
    Cylinder {
        half_height_m: f64,
        radius_m: f64,
    },
    Sphere {
        radius_m: f64,
    },
    ConvexPoints {
        points_m: Vec<[f64; 3]>,
    },
}

/// Wheel tread / roller contact model on a wheel collider.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum WheelSurfaceKind {
    /// Omni-directional wheel: high longitudinal traction, low lateral roller rolling resistance.
    #[default]
    Omni,
    /// Solid rubber traction wheel: high longitudinal and lateral grip.
    Traction,
}

impl WheelSurfaceKind {
    pub const fn contact_material(self) -> crate::ContactMaterial {
        match self {
            Self::Omni => crate::ContactMaterial::OMNIWHEEL_RUBBER,
            Self::Traction => crate::ContactMaterial::TRACTION_RUBBER,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "surface", rename_all = "snake_case")]
pub enum ColliderSurface {
    #[default]
    Standard,
    /// Anisotropic wheel/omniwheel roller contact surface solved on Rapier manifolds.
    AnisotropicWheel {
        kind: WheelSurfaceKind,
        /// Unit spin axle in the parent rigid body's local frame.
        spin_axis_local: [f64; 3],
        radius_m: f64,
    },
}

fn is_false(v: &bool) -> bool {
    !*v
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ColliderSpec {
    pub local_pos_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub local_quat_xyzw: [f64; 4],
    pub shape: ColliderShape,
    /// When omitted, infer a wheel tread from the wheel kind or use aluminum.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<crate::ContactMaterial>,
    #[serde(default = "default_restitution")]
    pub restitution: f64,
    #[serde(default)]
    pub is_sensor: bool,
    #[serde(default)]
    pub surface: ColliderSurface,
    /// Exact Onshape CAD occurrence path that produced this collider (when known).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub occurrence: Vec<String>,
    /// Clear/tinted dielectric sheets transmit 940 nm ToF distance-sensor rays near normal incidence.
    #[serde(default, skip_serializing_if = "is_false")]
    pub optically_clear: bool,
}

impl ColliderSpec {
    pub fn contact_material(&self) -> crate::ContactMaterial {
        self.material.unwrap_or_else(|| match self.surface {
            ColliderSurface::Standard => crate::ContactMaterial::ALUMINUM,
            ColliderSurface::AnisotropicWheel { kind, .. } => kind.contact_material(),
        })
    }
}

fn default_restitution() -> f64 {
    0.10
}
fn default_body_inertia() -> [f64; 3] {
    [0.005, 0.005, 0.005]
}
fn default_connection_efficiency() -> f64 {
    0.92
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BodySpec {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub is_chassis: bool,
    pub mass_kg: f64,
    #[serde(default)]
    pub com_local_m: [f64; 3],
    #[serde(default = "default_body_inertia")]
    pub inertia_diag_kg_m2: [f64; 3],
    /// Initial pose relative to the drivetrain origin `[right, forward, up]`.
    #[serde(default)]
    pub initial_pos_local_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub initial_quat_xyzw: [f64; 4],
    #[serde(default)]
    pub colliders: Vec<ColliderSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_node: Option<String>,
}

/// Explicit Onshape mate joint kinds active in the current drivetrain model.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum JointKind {
    Revolute {
        axis: [f64; 3],
        limits_rad: Option<[f64; 2]>,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct JointSpec {
    pub id: String,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_feature_id: Option<String>,
    pub parent_body: String,
    pub child_body: String,
    pub kind: JointKind,
    pub parent_anchor_m: [f64; 3],
    pub child_anchor_m: [f64; 3],
    #[serde(default)]
    pub damping: f64,
    #[serde(default)]
    pub stiffness: f64,
    #[serde(default)]
    pub home_position: f64,
}

/// Explicit mechanical relation between two revolute joints (derived strictly from Onshape mate relations).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ConnectionKind {
    /// Explicit Onshape `GEAR` mate relation:
    /// `omega_b = (if reverse_direction { +1 } else { -1 }) * ratio_b_per_a * omega_a`.
    GearRelation {
        ratio_b_per_a: f64,
        #[serde(default)]
        reverse_direction: bool,
    },
    /// Chain drive with angular travel between taut runs.
    Chain {
        ratio_b_per_a: f64,
        #[serde(default)]
        slack_rad: f64,
    },
}

impl ConnectionKind {
    /// Signed kinematic velocity ratio `omega_b / omega_a` for rigid couplings.
    pub fn signed_ratio_b_per_a(&self) -> Option<f64> {
        match *self {
            Self::GearRelation {
                ratio_b_per_a,
                reverse_direction,
            } => (ratio_b_per_a.is_finite() && ratio_b_per_a.abs() > 1e-9).then(|| {
                let sign = if reverse_direction { 1.0 } else { -1.0 };
                sign * ratio_b_per_a
            }),
            Self::Chain { ratio_b_per_a, .. } => {
                (ratio_b_per_a.is_finite() && ratio_b_per_a.abs() > 1e-9).then_some(ratio_b_per_a)
            }
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MechanicalConnectionSpec {
    pub id: String,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_feature_id: Option<String>,
    pub joint_a: String,
    pub joint_b: String,
    pub kind: ConnectionKind,
    #[serde(default = "default_connection_efficiency")]
    pub efficiency: f64,
}
