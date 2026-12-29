//! Replay transforms for surveyed CAD joints.
use std::collections::BTreeMap;

use glam::{Mat4, Quat, Vec3, vec3};
use ozton_analysis::project::{CadJoint, CadJointMotion};
use ozton_log::{JointPosition, JointSource};

use crate::cad::Instance;

#[derive(Default)]
pub struct Articulation {
    axes: Vec<Axis>,
    per_instance: Vec<Vec<usize>>,
}

struct Axis {
    name: String,
    origin: Vec3,
    direction: Vec3,
    motion: CadJointMotion,
    rest: f32,
}

impl Articulation {
    pub fn bind(
        joints: &BTreeMap<String, CadJoint>,
        instances: &[Instance],
    ) -> (Self, Vec<String>) {
        if joints.is_empty() {
            return (Self::default(), Vec::new());
        }
        let mut axes = Vec::with_capacity(joints.len());
        let mut per_instance = vec![Vec::new(); instances.len()];
        let mut issues = Vec::new();
        for (name, joint) in joints {
            let origin = view_coordinates(joint.origin_right_forward_up_m);
            let Some(direction) = view_coordinates(joint.axis_right_forward_up)
                .try_normalize()
                .filter(|_| origin.is_finite() && joint.position_at_rest.is_finite())
            else {
                issues.push(format!("CAD joint {name} requires a finite origin, nonzero axis, and finite rest position"));
                continue;
            };
            let mut matched = false;
            for (instance, joints) in instances.iter().zip(&mut per_instance) {
                let depth = match joint.gltf_node {
                    Some(node) => instance.nodes.iter().position(|&index| index == node),
                    None => instance
                        .path
                        .starts_with(&joint.onshape_occurrence)
                        .then_some(joint.onshape_occurrence.len()),
                };
                if let Some(depth) = depth {
                    joints.push((depth, axes.len()));
                    matched = true;
                }
            }
            if !matched {
                issues.push(format!(
                    "CAD joint {name} does not match any displayed geometry"
                ));
                continue;
            }
            axes.push(Axis {
                name: name.to_owned(),
                origin,
                direction,
                motion: joint.motion,
                rest: joint.position_at_rest,
            });
        }
        let per_instance = per_instance
            .into_iter()
            .map(|mut joints| {
                joints.sort_unstable();
                joints.into_iter().map(|(_, axis)| axis).collect()
            })
            .collect();
        (Self { axes, per_instance }, issues)
    }

    pub fn matches(&self, joint: &JointPosition<'_>) -> bool {
        joint.source == JointSource::Robot
            && self
                .axes
                .iter()
                .any(|a| a.name == joint.name && a.motion.unit() == joint.unit.symbol())
    }

    pub fn pose<'a>(&self, observations: impl Iterator<Item = JointPosition<'a>>) -> Vec<Mat4> {
        let mut transforms = vec![Mat4::IDENTITY; self.axes.len()];
        for joint in observations.filter(|joint| joint.source == JointSource::Robot) {
            let Some(index) = self.axes.iter().position(|axis| axis.name == joint.name) else {
                continue;
            };
            let axis = &self.axes[index];
            if joint.unit.symbol() != axis.motion.unit() {
                continue;
            }
            transforms[index] = axis.transform(joint.position as f32 - axis.rest);
        }
        transforms
    }

    pub fn transform_instance(&self, instance: usize, pose: &[Mat4]) -> Mat4 {
        self.per_instance
            .get(instance)
            .into_iter()
            .flatten()
            .fold(Mat4::IDENTITY, |transform, &axis| transform * pose[axis])
    }
}

impl Axis {
    fn transform(&self, delta: f32) -> Mat4 {
        match self.motion {
            CadJointMotion::Translation => Mat4::from_translation(self.direction * delta),
            CadJointMotion::Rotation => {
                let rotation = Quat::from_axis_angle(self.direction, delta);
                Mat4::from_rotation_translation(rotation, self.origin - rotation * self.origin)
            }
        }
    }
}

fn view_coordinates([right, forward, up]: [f32; 3]) -> Vec3 {
    vec3(right, up, -forward)
}
