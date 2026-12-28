use std::path::Path;

use super::{BUNDLE_DIR, DrivetrainOrigin, RobotCadBundle};
use crate::spec::{CadModelSpec, FootprintSpec, OnshapeAssemblyId, quat_mul};

impl RobotCadBundle {
    pub(super) fn compile_geometry(
        &self,
        origin: DrivetrainOrigin,
        chassis_id: &str,
    ) -> CadModelSpec {
        let (trans_m, rot_xyzw) = origin.onshape_to_drivetrain_transform();
        let total_rot_xyzw = quat_mul(rot_xyzw, self.constraints.cad_to_z_up_quat_xyzw);

        let body_occurrences = self
            .constraints
            .bodies
            .iter()
            .map(|b| (b.id.clone(), b.occurrences.clone()))
            .collect();
        // Keep unassigned devices in the mesh bindings so they remain selectable in the editor.
        let component_occurrences = self
            .constraints
            .motors
            .iter()
            .map(|m| (m.id.clone(), m.occurrence.clone()))
            .chain(
                self.constraints
                    .sensors
                    .iter()
                    .map(|s| (s.id.clone(), s.occurrence.clone())),
            )
            .collect();
        let glb_path = Path::new(BUNDLE_DIR).join(&self.manifest.meshes_file);
        let connectors = self
            .constraints
            .connectors
            .iter()
            .cloned()
            .map(|mut connector| {
                if connector.body_id == chassis_id {
                    connector.position_body_m =
                        origin.point_to_drivetrain(connector.position_body_m);
                }
                connector
            })
            .collect();
        CadModelSpec {
            chain_runs: Vec::new(),
            glb_path,
            metres_per_unit: 1.0,
            translation_m: trans_m,
            rotation_xyzw: total_rot_xyzw,
            body_occurrences,
            onshape_assembly: Some(OnshapeAssemblyId {
                document_id: self.manifest.onshape.document_id.clone(),
                element_id: self.manifest.onshape.element_id.clone(),
            }),
            component_occurrences,
            connectors,
        }
    }

    pub(super) fn cad_footprint(&self) -> FootprintSpec {
        let origin = self.effective_drivetrain_origin();
        // Compute robot footprint relative to drivetrain origin from CAD bounds.
        let bmin = self.constraints.cad_bounds_min_onshape_m;
        let bmax = self.constraints.cad_bounds_max_onshape_m;
        let mut fmin = [f64::INFINITY; 3];
        let mut fmax = [f64::NEG_INFINITY; 3];
        for sx in [bmin[0], bmax[0]] {
            for sy in [bmin[1], bmax[1]] {
                for sz in [bmin[2], bmax[2]] {
                    let p = origin.point_to_drivetrain([sx, sy, sz]);
                    for k in 0..3 {
                        fmin[k] = fmin[k].min(p[k]);
                        fmax[k] = fmax[k].max(p[k]);
                    }
                }
            }
        }
        FootprintSpec {
            left_m: (-fmin[0]).max(0.05),
            right_m: fmax[0].max(0.05),
            rear_m: (-fmin[1]).max(0.05),
            front_m: fmax[1].max(0.05),
            height_m: fmax[2].max(0.08),
            tracking_origin_m: [0.0; 3],
        }
    }
}
