//! Replay transforms for surveyed CAD joints.
use std::collections::BTreeMap;

use ozton_analysis::project::{CadJoint, CadJointMotion};
use ozton_diagnostics::wire::{JointPosition, JointSource};

use super::glb::Instance;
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
    pub(super) fn bind(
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

    pub(super) fn pose<'a>(
        &self,
        observations: impl Iterator<Item = JointPosition<'a>>,
    ) -> Vec<Mat4> {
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
    fn reimport_rebinds_recorded_motion_and_reports_replaced_occurrences() {
        use std::time::Duration;

        use ozton_analysis::mechanism_playback;
        use ozton_diagnostics::wire::{FILE_HEADER, JointUnit};

        let joint = |part: &str| CadJoint {
            motion: CadJointMotion::Translation,
            onshape_occurrence: vec![part.into()],
            gltf_node: None,
            axis_right_forward_up: [0.0, 0.0, 1.0],
            origin_right_forward_up_m: [0.0; 3],
            position_at_rest: 0.10,
        };
        let joints = BTreeMap::from([
            ("arm".into(), joint("arm-old")),
            ("lift".into(), joint("lift-carriage")),
        ]);
        let mesh = |node, occurrence: &str| Instance {
            mesh: 0,
            transform: Mat4::IDENTITY,
            path: vec![occurrence.into()],
            nodes: vec![node],
        };
        let mut bytes = FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for (ms, position) in [(10, 0.15), (50, 0.55)] {
            JointPosition {
                source: JointSource::Robot,
                name: "lift",
                unit: JointUnit::Metres,
                position,
                velocity: None,
            }
            .encode(&mut frame, Duration::from_millis(ms))
            .unwrap();
            bytes.extend_from_slice(&frame);
        }
        let recording = ozton_analysis::log::parse(bytes.as_slice()).unwrap();

        let initial = [mesh(7, "lift-carriage"), mesh(8, "arm-old")];
        let (model, issues) = Articulation::bind(&joints, &initial);
        assert!(issues.is_empty());
        let pose = model.pose(mechanism_playback::at(&recording[0], 0.020));
        let lift = Mat4::from_translation(vec3(0.0, 0.25, 0.0));
        assert!(model.transform_instance(0, &pose).abs_diff_eq(lift, 1e-6));

        let revised = [mesh(13, "arm-new"), mesh(14, "lift-carriage")];
        let (model, issues) = Articulation::bind(&joints, &revised);
        assert_eq!(
            issues,
            ["CAD joint arm does not match any displayed geometry"]
        );
        let pose = model.pose(mechanism_playback::at(&recording[0], 0.020));
        assert_eq!(model.transform_instance(0, &pose), Mat4::IDENTITY);
        assert!(model.transform_instance(1, &pose).abs_diff_eq(lift, 1e-6));
    }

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
