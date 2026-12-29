//! A lift rail on a support, with a pin on the carriage and an optional upper stop.
//! The pin's projection along the rail sets travel. Preserve its lateral offset.
use std::collections::BTreeMap;

use rapier3d_f64::prelude::{PhysicsWorld as RapierWorld, *};
use serde::{Deserialize, Serialize};

use super::route::{connector, position};
use crate::SimRobotSpec;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinearSlide {
    pub lower: String,
    pub upper: String,
    pub carriage: String,
    /// The upper reference defines the direction only when the CAD mate has no upper limit.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub open_upper: bool,
}

impl LinearSlide {
    /// The authored span provides a finite drag scale even for a one-sided rail.
    pub fn span(&self, robot: &SimRobotSpec) -> Result<f64, crate::ModelError> {
        let base = connector(robot, &self.lower)?;
        let end = connector(robot, &self.upper)?;
        Ok(Vector::from(end.position_body_m).distance(base.position_body_m.into()))
    }

    pub(crate) fn limits(&self, travel: f64, length: f64) -> [f64; 2] {
        [
            -travel,
            if self.open_upper {
                f64::MAX
            } else {
                length - travel
            },
        ]
    }

    pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        let lower = connector(robot, &self.lower)?;
        let upper = connector(robot, &self.upper)?;
        let pin = connector(robot, &self.carriage)?;
        if lower.body_id != upper.body_id || pin.body_id == lower.body_id {
            return Err("choose two points on one support and a separate moving carriage".into());
        }
        let rail = position(robot, upper) - position(robot, lower);
        // Allow roundoff at a stop after transforming between CAD frames.
        const TOLERANCE_M: f64 = 1e-9;
        let length = rail.length();
        if !length.is_finite() || length <= TOLERANCE_M {
            return Err("choose two distinct rail points".into());
        }
        let travel = (position(robot, pin) - position(robot, lower)).dot(rail / length);
        if !travel.is_finite()
            || travel < -TOLERANCE_M
            || (!self.open_upper && travel > length + TOLERANCE_M)
        {
            return Err("place the carriage inside the rail limits".into());
        }
        Ok(())
    }

    pub fn install(
        &self,
        robot: &SimRobotSpec,
        links: &BTreeMap<String, RigidBodyHandle>,
        sim: &mut RapierWorld,
    ) {
        let find = |id: &str| connector(robot, id).expect("validated slide");
        let (lower, upper, pin) = (find(&self.lower), find(&self.upper), find(&self.carriage));
        let (parent, child) = (links[&lower.body_id], links[&pin.body_id]);
        let (p, c) = (sim.bodies[parent].position(), sim.bodies[child].position());
        let start = Vector::from(lower.position_body_m);
        let rail = Vector::from(upper.position_body_m) - start;
        let axis = rail.normalize();
        let rotation = Rotation::from_rotation_arc(Vector::X, axis);
        let local = Vector::from(pin.position_body_m);
        let pin_in_parent = p.inverse_transform_point(c.transform_point(local));
        let travel = (pin_in_parent - start).dot(axis);
        let joint = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
            .local_frame1(Pose::from_parts(pin_in_parent, rotation))
            .local_frame2(Pose::from_parts(
                local,
                c.rotation.inverse() * p.rotation * rotation,
            ))
            .limits(JointAxis::LinX, self.limits(travel, rail.length()))
            .contacts_enabled(true);
        sim.insert_impulse_joint(parent, child, joint);
    }
}
