//! A lift rail between two stops on a support, with a pin on the carriage.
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
}

impl LinearSlide {
    pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        let lower = connector(robot, &self.lower)?;
        let upper = connector(robot, &self.upper)?;
        let pin = connector(robot, &self.carriage)?;
        if lower.body_id != upper.body_id || pin.body_id == lower.body_id {
            return Err("choose two stops on one support and a separate moving carriage".into());
        }
        let rail = position(robot, upper) - position(robot, lower);
        // Allow roundoff at a stop after transforming between CAD frames.
        const TOLERANCE_M: f64 = 1e-9;
        let length = rail.length();
        if !length.is_finite() || length <= TOLERANCE_M {
            return Err("choose two distinct rail stops".into());
        }
        let travel = (position(robot, pin) - position(robot, lower)).dot(rail / length);
        if !(-TOLERANCE_M..=length + TOLERANCE_M).contains(&travel) {
            return Err("place the carriage between the rail stops".into());
        }
        Ok(())
    }

    pub fn install(
        &self,
        robot: &SimRobotSpec,
        links: &BTreeMap<String, RigidBodyHandle>,
        sim: &mut RapierWorld,
    ) -> ImpulseJointHandle {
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
        let travel = (pin_in_parent - start).dot(axis).clamp(0.0, rail.length());
        let joint = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
            .local_frame1(Pose::from_parts(pin_in_parent, rotation))
            .local_frame2(Pose::from_parts(
                local,
                c.rotation.inverse() * p.rotation * rotation,
            ))
            .limits(JointAxis::LinX, [-travel, rail.length() - travel])
            .contacts_enabled(true);
        sim.insert_impulse_joint(parent, child, joint)
    }
}

impl LinearSlide {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, slide) in profiles {
            slide
                .validate(robot)
                .map_err(|e| format!("slide {id}: {e}"))?;
        }
        Ok(())
    }
}
