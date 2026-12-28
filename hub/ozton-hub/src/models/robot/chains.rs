//! Replay the same carrier and two sprocket bindings used by the physics solver.
use std::collections::{BTreeMap, HashMap};

use ozton_scene::cad::chain::Drive;

use super::{rigid_transform, Assembly, BodyPose, Mat4, SimRobotSpec, Vec3};

pub(super) struct Run {
    drive: Drive,
    wheels: [(String, Mat4); 2],
}

pub(super) fn bind(assembly: &Assembly, spec: &SimRobotSpec) -> HashMap<usize, Run> {
    let rest = |id: &str| {
        let body = spec.bodies.iter().find(|body| body.id == id)?;
        Some(rigid_transform(
            body.initial_pos_local_m.map(|x| x as f32),
            body.initial_quat_xyzw.map(|x| x as f32),
        ))
    };
    spec.cad
        .iter()
        .flat_map(|cad| &cad.chain_runs)
        .filter_map(|run| {
            let index = assembly
                .instances
                .iter()
                .position(|i| i.path == run.occurrence)?;
            let chain_rest = rest(&run.carrier)? * run.local;
            let [a, b] = run.joints.map(|i| {
                let id = &spec.joints.get(i)?.child_body;
                Some((id.clone(), rest(id)?.inverse() * chain_rest))
            });
            Some((
                index,
                Run {
                    drive: run.drive.clone(),
                    wheels: [a?, b?],
                },
            ))
        })
        .collect()
}

impl Run {
    pub(super) fn links(
        &self,
        carrier: Mat4,
        poses: &BTreeMap<String, BodyPose>,
    ) -> Option<impl Iterator<Item = Mat4> + '_> {
        let to_chain = carrier.inverse();
        let [a, b] = self.wheels.each_ref().map(|(id, rest)| {
            let pose = poses.get(id)?;
            let delta = to_chain * rigid_transform(pose.position_m, pose.rotation_xyzw) * *rest;
            Some(self.drive.rotation(delta))
        });
        let radians = a?;
        let lead = radians - b?;
        let gravity = to_chain.transform_vector3(Vec3::NEG_Z);
        if !lead.is_finite() || !gravity.is_finite() {
            return None;
        }
        Some(self.drive.loaded_transforms(radians, lead, gravity))
    }
}
