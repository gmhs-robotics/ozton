//! Resolve attachment owners once per loaded assembly. The GLB has occurrence IDs
//! and cleaned part labels, whereas assembly mates store a full display path.
use ozton_robot_model::CadConnector;

use super::*;

impl RobotModel {
    pub(crate) fn mount_paths(&self, spec: &SimRobotSpec) -> &HashMap<String, Vec<String>> {
        self.mounts.get_or_init(|| {
            spec.cad
                .iter()
                .flat_map(|cad| &cad.connectors)
                .filter_map(|c| {
                    let path = if ozton_onshape_import::sprocket::is_measured(c) {
                        serde_json::from_str(c.owner.strip_prefix("sprocket:")?).ok()?
                    } else {
                        self.connector_path(c).map(<[String]>::to_vec).or_else(|| {
                            ozton_robot_model::components::mechanical::cable::route::support(
                                spec, c,
                            )
                            .map(|s| s.occurrence.to_vec())
                        })?
                    };
                    Some((c.id.clone(), path))
                })
                .collect()
        })
    }

    fn connector_path(&self, c: &CadConnector) -> Option<&[String]> {
        let label = ozton_onshape_import::vex_catalog::part_label(&c.owner);
        let point = Vec3::from(c.position_body_m.map(|v| v as f32));
        let mut closest = None;
        for (instance, binding) in self.assembly.instances.iter().zip(&self.bindings) {
            let Some(binding) = binding.as_ref().filter(|b| b.body_id == c.body_id) else {
                continue;
            };
            if instance.path.is_empty() {
                continue;
            }
            if let Some((owner, _)) = c.id.rsplit_once('/') {
                if instance
                    .path
                    .iter()
                    .map(String::as_str)
                    .eq(owner.split('/'))
                {
                    return Some(&instance.path);
                }
            }
            if instance.label != label {
                continue;
            }
            // Repeated parts on one body share a label. Compare in mesh space,
            // then measure the offset in metres in the common body frame.
            let mesh = self.assembly.meshes[instance.mesh].as_ref()?;
            let local = binding.local_mesh.inverse().transform_point3(point);
            let near = binding
                .local_mesh
                .transform_point3(local.clamp(mesh.min, mesh.max));
            let distance = near.distance_squared(point);
            if distance.is_finite() && closest.is_none_or(|(d, _)| distance < d) {
                closest = Some((distance, instance.path.as_slice()));
            }
        }
        closest.map(|(_, p)| p)
    }
}
