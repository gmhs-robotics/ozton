//! Optional geometry for BODY_POSES and the ROBOT_POSE screen_plane field.
//! Body keys are stable component names. Positions use metres in the
//! right, forward, up field frame. Orientations are XYZW quaternions.
use serde::{Deserialize, Serialize};

/// Rigid body pose in the Z-up field frame.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BodyPose {
    /// Resolved string spans and arcs in world coordinates, on the chassis entry.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub cable_segments: std::collections::BTreeMap<String, Vec<[[f32; 3]; 2]>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tread_patches: Vec<TreadPatch>,
    /// Band centerlines in world coordinates, carried by the chassis entry.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub rubber_band_loops: std::collections::BTreeMap<String, Vec<[f32; 3]>>,
    pub position_m: [f32; 3],
    pub rotation_xyzw: [f32; 4],
}

/// Plane of a flattened tread, expressed in the owning rigid body's frame.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TreadPatch {
    pub occurrence: Vec<String>,
    pub outward: [f32; 3],
    pub plane_m: f32,
    pub compression_m: f32,
}

/// World-space LCD plane in right, forward, up coordinates.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ScreenPlane {
    pub center: [f32; 3],
    pub right: [f32; 3],
    pub down: [f32; 3],
}

impl ScreenPlane {
    pub fn is_valid(self) -> bool {
        [self.center, self.right, self.down]
            .into_iter()
            .flatten()
            .all(f32::is_finite)
            && self.right.iter().any(|&x| x != 0.0)
            && self.down.iter().any(|&x| x != 0.0)
    }
}
