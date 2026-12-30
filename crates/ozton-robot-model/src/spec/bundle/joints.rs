use super::{DrivetrainOrigin, RobotCadBundle};
use crate::spec::{ConnectionKind, JointKind, JointSpec, MechanicalConnectionSpec};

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

    pub(super) fn compile_connections(&self) -> Vec<MechanicalConnectionSpec> {
        let mut connections = Vec::new();
        for rel in &self.constraints.gear_relations {
            let ov = self.overrides.gear_relations.get(&rel.id);
            if ov.is_some_and(|o| o.disabled) {
                continue;
            }
            let ratio_b_per_a = ov
                .and_then(|o| o.ratio_b_per_a)
                .unwrap_or(rel.ratio_b_per_a);
            let reverse_direction = ov
                .and_then(|o| o.reverse_direction)
                .unwrap_or(rel.reverse_direction);
            connections.push(MechanicalConnectionSpec {
                id: rel.id.clone(),
                name: rel.name.clone(),
                onshape_feature_id: Some(rel.onshape_feature_id.clone()),
                joint_a: rel.joint_a.clone(),
                joint_b: rel.joint_b.clone(),
                kind: self.overrides.components.chains.get(&rel.id).map_or(
                    ConnectionKind::GearRelation {
                        ratio_b_per_a,
                        reverse_direction,
                    },
                    |chain| chain.connect(ratio_b_per_a),
                ),
                efficiency: rel.efficiency,
            });
        }

        connections
    }
}
