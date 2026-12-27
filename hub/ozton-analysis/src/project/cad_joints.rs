use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CadJointMotion {
    Translation,
    Rotation,
}

impl CadJointMotion {
    pub fn unit(self) -> &'static str {
        match self {
            Self::Translation => "m",
            Self::Rotation => "rad",
        }
    }
}

/// Rest geometry driven by a joint of the same name in the recording.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CadJoint {
    pub motion: CadJointMotion,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub onshape_occurrence: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gltf_node: Option<usize>,
    pub axis_right_forward_up: [f32; 3],
    #[serde(default)]
    pub origin_right_forward_up_m: [f32; 3],
    #[serde(default)]
    pub position_at_rest: f32,
}

pub(super) fn validate(joints: &BTreeMap<String, CadJoint>) -> Result<(), crate::AnalysisError> {
    let mut selectors = std::collections::BTreeSet::new();
    let mut uses_nodes = None;
    for (name, joint) in joints {
        let uses_node = joint.gltf_node.is_some();
        let axis_length_squared = joint
            .axis_right_forward_up
            .iter()
            .map(|v| v * v)
            .sum::<f32>();
        if name.trim().is_empty()
            || joint.onshape_occurrence.is_empty() != uses_node
            || joint
                .onshape_occurrence
                .iter()
                .any(|id| id.trim().is_empty())
            || !axis_length_squared.is_finite()
            || axis_length_squared <= 1e-12
            || !joint
                .origin_right_forward_up_m
                .iter()
                .all(|axis| axis.is_finite())
            || !joint.position_at_rest.is_finite()
        {
            return Err(format!(
                "Invalid CAD joint {name}. Specify one selector and a finite axis and rest position."
            ).into());
        }
        if uses_nodes
            .replace(uses_node)
            .is_some_and(|previous| previous != uses_node)
        {
            return Err("Use the same CAD joint selector type throughout this model".into());
        }
        if !selectors.insert((joint.gltf_node, &joint.onshape_occurrence)) {
            return Err(format!("CAD joint {name} repeats a geometry selector").into());
        }
    }
    Ok(())
}

pub(super) fn validate_simulation(
    joints: &BTreeMap<String, CadJoint>,
) -> Result<(), crate::AnalysisError> {
    validate(joints)?;
    if joints.values().any(|joint| joint.gltf_node.is_some()) {
        return Err("Simulation replay joints require Onshape occurrence IDs".into());
    }
    Ok(())
}
