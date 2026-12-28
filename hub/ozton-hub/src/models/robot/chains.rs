//! Match the actual wrapped sprockets once at load, independently for each
//! occurrence of a shared chain mesh.
use std::collections::{BTreeMap, HashMap};

use ozton_scene::cad::chain::{Drive, Route};

use super::{rigid_transform, Assembly, Binding, BodyPose, Mat4, Vec3};

pub(super) struct Run {
    drive: Drive,
    driver: String,
    chain_in_driver: Mat4,
}

pub(super) fn bind(assembly: &Assembly, bindings: &[Option<Binding>]) -> HashMap<usize, Run> {
    assembly
        .instances
        .iter()
        .enumerate()
        .filter_map(|(i, part)| {
            let route = &assembly.meshes[part.mesh].as_ref()?.chain.as_ref()?.route;
            let carrier = bindings.get(i)?.as_ref()?;
            let run = Run::fit(assembly, bindings, route, part.transform.inverse(), carrier)?;
            Some((i, run))
        })
        .collect()
}

impl Run {
    fn fit(
        assembly: &Assembly,
        bindings: &[Option<Binding>],
        route: &Route,
        to_chain: Mat4,
        carrier: &Binding,
    ) -> Option<Self> {
        let mut wheels = assembly
            .instances
            .iter()
            .enumerate()
            .filter_map(|(i, part)| {
                if !part.label.contains("Sprocket") {
                    return None;
                }
                let teeth = part
                    .label
                    .split_whitespace()
                    .find_map(|word| word.strip_suffix('T')?.parse::<usize>().ok())?;
                let mesh = assembly.meshes[part.mesh].as_ref()?;
                let extent = mesh.max - mesh.min;
                let axle = (0..3).min_by(|&a, &b| extent[a].total_cmp(&extent[b]))?;
                let local = to_chain * part.transform;
                let center = local.transform_point3(0.5 * (mesh.max + mesh.min));
                let axis = local.transform_vector3(Vec3::AXES[axle]);
                route
                    .wraps(center, axis, teeth)
                    .then_some((i, center, teeth, local))
            });
        let (i, a, teeth, local) = wheels.next()?;
        let (j, b, other, _) = wheels.next()?;
        if wheels.next().is_some() || teeth != other {
            return None;
        }
        let driver = bindings.get(i)?.as_ref()?;
        let follower = bindings.get(j)?.as_ref()?;
        if driver.body_id == carrier.body_id
            || follower.body_id == carrier.body_id
            || driver.body_id == follower.body_id
        {
            return None;
        }
        Some(Self {
            drive: route.drive([a, b], teeth)?,
            driver: driver.body_id.clone(),
            chain_in_driver: driver.local_mesh * local.inverse(),
        })
    }

    pub(super) fn links(
        &self,
        carrier: Mat4,
        poses: &BTreeMap<String, BodyPose>,
    ) -> Option<impl Iterator<Item = Mat4> + '_> {
        let driver = poses.get(&self.driver)?;
        let to_chain = carrier.inverse();
        let delta = to_chain
            * rigid_transform(driver.position_m, driver.rotation_xyzw)
            * self.chain_in_driver;
        let radians = self.drive.rotation(delta);
        let gravity = to_chain.transform_vector3(Vec3::NEG_Z);
        if !radians.is_finite() || !gravity.is_finite() {
            return None;
        }
        Some(self.drive.transforms(radians, gravity))
    }
}
