use rapier3d_f64::prelude::{Rotation, Vector};

use super::{Winding, geometry::Site};
use crate::{CadConnector, SimRobotSpec};

/// Select the outermost coaxial cylinder at the connector's axial station.
/// A through-shaft can occupy the same space as its spacer.
pub fn support<'a>(robot: &'a SimRobotSpec, c: &CadConnector) -> Option<&'a crate::ColliderSpec> {
    let body = robot.bodies.iter().find(|b| b.id == c.body_id)?;
    body.colliders
        .iter()
        .filter_map(|col| {
            let crate::ColliderShape::Cylinder {
                half_height_m,
                radius_m,
            } = col.shape
            else {
                return None;
            };
            let offset = Rotation::from_array(col.local_quat_xyzw).inverse()
                * (Vector::from(c.position_body_m) - Vector::from(col.local_pos_m));
            (!col.is_sensor
                && offset.truncate().length() <= ozton_rigid_body::CONTACT_TOLERANCE_M
                && offset.z.abs() <= half_height_m)
                .then_some((radius_m, col))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, col)| col)
}

impl<P> Site<P> {
    pub(super) fn bind(
        robot: &SimRobotSpec,
        c: &CadConnector,
        body: P,
        winding: Option<Winding>,
        rope_radius: f64,
    ) -> Result<Self, crate::ModelError> {
        let mut node = Site {
            body,
            center: c.position_body_m.into(),
            axis: Vector::ZERO,
            radius: 0.,
        };
        if let Some(turn) = winding {
            let col = support(robot, c)
                .ok_or_else(|| format!("{} needs a centered cylindrical support", c.name))?;
            let crate::ColliderShape::Cylinder { radius_m, .. } = col.shape else {
                unreachable!()
            };
            node.radius = radius_m + rope_radius;
            node.axis = Rotation::from_array(col.local_quat_xyzw) * Vector::Z;
            if turn == Winding::Negative {
                node.axis = -node.axis;
            }
        }
        Ok(node)
    }
}
