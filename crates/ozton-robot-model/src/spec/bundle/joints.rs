use super::{DrivetrainOrigin, RobotCadBundle};
use crate::spec::{JointKind, JointSpec};

impl RobotCadBundle {
    pub(super) fn compile_joints(
        &self,
        origin: DrivetrainOrigin,
        chassis_id: &str,
    ) -> Vec<JointSpec> {
        self.constraints
            .joints
            .iter()
            .map(|j| {
                let (parent_anchor_m, axis) = if j.parent_body == chassis_id {
                    (
                        origin.point_to_drivetrain(j.parent_anchor_m),
                        origin.vector_to_drivetrain(j.axis_in_parent),
                    )
                } else {
                    (j.parent_anchor_m, j.axis_in_parent)
                };
                JointSpec {
                    id: j.id.clone(),
                    name: j.name.clone(),
                    onshape_feature_id: Some(j.onshape_feature_id.clone()),
                    parent_body: j.parent_body.clone(),
                    child_body: j.child_body.clone(),
                    kind: JointKind::Revolute {
                        axis,
                        limits_rad: j.limits_rad,
                    },
                    parent_anchor_m,
                    child_anchor_m: j.child_anchor_m,
                    damping: self
                        .overrides
                        .components
                        .joint_damping_nm_s_rad
                        .get(&j.id)
                        .copied()
                        .unwrap_or(j.damping),
                    stiffness: 0.0,
                    home_position: 0.0,
                }
            })
            .collect()
    }
}
