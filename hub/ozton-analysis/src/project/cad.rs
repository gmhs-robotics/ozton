use std::{collections::BTreeMap, path::PathBuf};

use serde::{Deserialize, Serialize};

use super::{cad_joints, CadJoint};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Cad {
    pub path: PathBuf,
    pub metres_per_unit: f64,
    pub translation_right_forward_up_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
    #[serde(default)]
    pub joints: BTreeMap<String, CadJoint>,
}

impl Cad {
    pub fn validate(&self) -> Result<(), crate::AnalysisError> {
        let scale = self.metres_per_unit as f32;
        let rotation_norm_squared = self
            .rotation_xyzw
            .iter()
            .map(|v| (*v as f32).powi(2))
            .sum::<f32>();
        if !scale.is_finite()
            || scale <= 0.0
            || !rotation_norm_squared.is_finite()
            || rotation_norm_squared <= 1e-12
            || !self
                .translation_right_forward_up_m
                .iter()
                .all(|v| (*v as f32).is_finite())
        {
            return Err("Invalid CAD transform".into());
        }
        cad_joints::validate(&self.joints)
    }
}
