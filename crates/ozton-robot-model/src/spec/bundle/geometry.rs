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

    /// Bounds follow the active drivetrain frame. Only the surveyed tracking offset is editable.
    pub fn cad_geometry(&self) -> ozton_robot::Geometry {
        self.effective_drivetrain_origin().frame().geometry(
            self.constraints.cad_bounds_min_onshape_m,
            self.constraints.cad_bounds_max_onshape_m,
            self.hardware
                .geometry
                .map_or([ozton_robot::Length::ZERO; 3], |g| g.tracking_origin),
        )
    }

    pub(super) fn cad_footprint(&self) -> FootprintSpec {
        let g = self.cad_geometry();
        FootprintSpec {
            left_m: g.left.metres(),
            right_m: g.right.metres(),
            front_m: g.front.metres(),
            rear_m: g.rear.metres(),
            height_m: g.height.expect("CAD bounds include height").metres(),
            tracking_origin_m: [0.; 3],
        }
    }
}
