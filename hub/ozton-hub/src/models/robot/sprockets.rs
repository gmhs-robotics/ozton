//! Resolve explicitly placed groove pairs first, then measure the selected CAD rims.
use ozton_onshape_import::sprocket::{named_pairs, Sprocket};
use ozton_simulator::{
    components::mechanical::rubber_band::net::{SprocketGrooves, CAD_TOLERANCE_M},
    CadConnector, RobotCadBundle,
};

use super::RobotModel;

impl RobotModel {
    pub(crate) fn roller_guides(
        &self,
        bundle: &RobotCadBundle,
        paths: [&[String]; 2],
    ) -> Result<([SprocketGrooves; 2], Vec<CadConnector>), &'static str> {
        let find = |path: &[String]| {
            let mut matches = self
                .assembly
                .instances
                .iter()
                .enumerate()
                .filter(|(_, p)| p.path == path);
            let (i, part) = matches.next()?;
            let binding = self.bindings.get(i)?.as_ref()?;
            (matches.next().is_none()
                && crate::workspaces::robot::object::kind_with_fallback(
                    Some(bundle),
                    path,
                    self.label_kinds[i],
                ) == "Sprocket")
                .then_some((part, binding))
        };
        let [Some((a, ba)), Some((b, bb))] = paths.map(find) else {
            return Err("Select two individual sprockets bound to the CAD model.");
        };
        if paths[0] == paths[1]
            || ba.body_id != bb.body_id
            || bundle.constraints.chassis_id() == Some(&ba.body_id)
        {
            return Err("Fasten two different sprockets to the same moving rotor in CAD.");
        }
        let connectors = &bundle.constraints.connectors;
        let options = named_pairs(connectors);
        let mut extra = Vec::new();
        let mut resolve = |part: &super::glb::Instance,
                           binding: &super::Binding,
                           other: &super::glb::Instance,
                           other_binding: &super::Binding| {
            let mut named = options.iter().filter(|(_, guide)| {
                connectors.iter().any(|c| {
                    c.id == guide.grooves[0]
                        && c.owner == part.owner
                        && c.body_id == binding.body_id
                })
            });
            if let Some((_, guide)) = named.next() {
                if named.next().is_some() {
                    return Err(
                        "Multiple groove pairs on one sprocket. Choose the ends under Parts.",
                    );
                }
                return Ok(guide.clone());
            }
            let mesh = self.assembly.meshes[part.mesh].as_ref().unwrap();
            let other_mesh = self.assembly.meshes[other.mesh].as_ref().unwrap();
            let profile = Sprocket::measure(mesh.gpu.source_triangles(),
                binding.local_mesh.transpose().to_cols_array().map(f64::from))
                .ok_or("Could not measure evenly spaced grooves. Add opposite OZTON_SPROCKET connectors in CAD.")?;
            let center = glam::DVec3::from_array(profile.center);
            let axis = glam::DVec3::from_array(profile.axis);
            let other_center = other_binding
                .local_mesh
                .transform_point3((other_mesh.min + other_mesh.max) * 0.5)
                .as_dvec3();
            let outward = center - other_center;
            if outward.reject_from_normalized(axis.normalize()).length() > CAD_TOLERANCE_M {
                return Err("Choose two coaxial sprockets.");
            }
            let pair = profile.guides(&part.path, &binding.body_id, outward.dot(axis) > 0.);
            let grooves = pair.each_ref().map(|c| c.id.clone());
            extra.extend(
                pair.into_iter()
                    .filter(|c| !connectors.iter().any(|old| old.id == c.id)),
            );
            Ok(SprocketGrooves {
                grooves,
                teeth: profile.teeth,
            })
        };
        let guides = [resolve(a, ba, b, bb)?, resolve(b, bb, a, ba)?];
        Ok((guides, extra))
    }
}

