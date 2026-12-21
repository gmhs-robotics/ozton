//! Replay transforms for surveyed CAD joints.
use ozton_analysis::{
    log::Row,
    project::{Cad, CadJointMotion},
};

use super::glb::Assembly;
use crate::render3d::{Mat4, Quat, Vec3, vec3};

#[derive(Default)]
pub(super) struct Articulation {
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
    pub(super) fn bind(cad: &Cad, assembly: &Assembly) -> Result<Self, String> {
        if cad.joints.is_empty() {
            return Ok(Self::default());
        }
        let mut axes = Vec::with_capacity(cad.joints.len());
        let mut per_instance = vec![Vec::new(); assembly.instances.len()];
        for (name, joint) in &cad.joints {
            let mut matched = false;
            for (instance, joints) in assembly.instances.iter().zip(&mut per_instance) {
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
                return Err(format!(
                    "CAD joint {name} does not match any displayed geometry"
                ));
            }
            axes.push(Axis {
                name: name.to_owned(),
                origin: view_coordinates(joint.origin_right_forward_up_m),
                direction: view_coordinates(joint.axis_right_forward_up).normalize(),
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
        Ok(Self { axes, per_instance })
    }

    pub(super) fn pose<'a>(&self, observations: impl Iterator<Item = &'a Row>) -> Vec<Mat4> {
        let mut transforms = vec![Mat4::IDENTITY; self.axes.len()];
        for row in observations.filter(|row| row.text("source") == "robot") {
            let Some(index) = self
                .axes
                .iter()
                .position(|axis| axis.name == row.text("name"))
            else {
                continue;
            };
            let axis = &self.axes[index];
            if row.text("unit") != axis.motion.unit() {
                continue;
            }
            let Some(position) = row.num("position").map(|value| value as f32) else {
                continue;
            };
            transforms[index] = axis.transform(position - axis.rest);
        }
        transforms
    }

    pub(super) fn transform_instance(&self, instance: usize, pose: &[Mat4]) -> Mat4 {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn moving_parent_carries_child_hinge_and_preserves_hinge_origin() {
        let lift = Axis {
            name: "lift".into(),
            origin: Vec3::ZERO,
            direction: Vec3::Y,
            motion: CadJointMotion::Translation,
            rest: 0.0,
        };
        let pivot = Axis {
            name: "pivot".into(),
            origin: vec3(0.0, 0.25, 0.0),
            direction: Vec3::X,
            motion: CadJointMotion::Rotation,
            rest: 0.0,
        };
        let transform = lift.transform(0.20) * pivot.transform(std::f32::consts::FRAC_PI_2);
        let hinge = transform.transform_point3(pivot.origin);
        let tip = transform.transform_point3(pivot.origin + Vec3::Y);
        assert!(hinge.abs_diff_eq(vec3(0.0, 0.45, 0.0), 1e-6));
        assert!(tip.abs_diff_eq(vec3(0.0, 0.45, 1.0), 1e-6));
    }
}
