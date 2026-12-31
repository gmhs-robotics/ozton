//! Motor-disabled mechanism preview using the production physics world.
use rapier3d_f64::prelude::{RigidBodyType, Vector};

use super::PhysicsWorld;
use crate::{SimRobotSpec, SimulationError, components::mechanical::cable::route::connector};

impl PhysicsWorld {
    /// Preview passive motion with the chassis clamped and all motor commands off.
    pub fn settle_start(
        robot: SimRobotSpec,
        ticks: u32,
    ) -> Result<crate::components::ComponentProfiles, SimulationError> {
        let mut world = Self::clamped(robot)?;
        for _ in 0..ticks {
            world.step(super::PHYSICS_TICK.as_secs_f64(), true);
        }
        world.finish_step();
        world.capture_start()
    }

    pub fn clamped(robot: SimRobotSpec) -> Result<Self, SimulationError> {
        let mut world = Self::new(robot, "empty", (0., 0., 0.), 1).map_err(|e| e.to_string())?;
        let chassis = world.robot_physics.chassis;
        world.engine.sim.bodies[chassis].set_body_type(RigidBodyType::Fixed, true);
        Ok(world)
    }

    pub(super) fn capture_start(
        &self,
    ) -> Result<crate::components::ComponentProfiles, SimulationError> {
        let mut result = self.robot.components.clone();
        self.read_coordinates(&mut result)?;
        for (id, installed) in &self.robot_physics.cables {
            let cable = result
                .cables
                .get_mut(id)
                .ok_or_else(|| format!("missing cable {id}"))?;
            if installed.state.unresolved {
                return Err(format!("Cannot resolve string {id} at this pose.").into());
            }
            installed
                .save_contacts_at(&self.engine.sim.bodies, cable)
                .map_err(|e| format!("{id}: {e}"))?;
        }
        Ok(result)
    }

    /// Read generalized coordinates without copying or editing component definitions.
    pub fn read_coordinates(
        &self,
        result: &mut crate::components::ComponentProfiles,
    ) -> Result<(), SimulationError> {
        let profiles = &self.robot.components;
        for b in &self.robot.bodies {
            if b.is_chassis
                || self.robot.joints.iter().any(|j| j.child_body == b.id)
                || profiles
                    .slides
                    .values()
                    .any(|s| connector(&self.robot, &s.carriage).is_ok_and(|c| c.body_id == b.id))
            {
                continue;
            }
            let p = self.engine.sim.bodies[self.robot_physics.links[&b.id]].position();
            result.start_free_bodies.insert(
                b.id.clone(),
                crate::components::FreeBodyPose {
                    position_m: p.translation.to_array(),
                    rotation_xyzw: p.rotation.to_array(),
                },
            );
        }
        for (joint, state) in self.robot.joints.iter().zip(&self.joints) {
            let crate::JointKind::Revolute { limits_rad, .. } = joint.kind;
            let angle = limits_rad.map_or(state.position, |[a, b]| state.position.clamp(a, b));
            result.start_joints_rad.insert(joint.id.clone(), angle);
        }
        for id in profiles.slides.keys() {
            result
                .start_slides_m
                .insert(id.clone(), self.slide_coordinate(id)?);
        }
        Ok(())
    }

    pub(super) fn slide_coordinate(&self, id: &str) -> Result<f64, SimulationError> {
        let [a, b] = self.robot.slide_limits(id)?;
        let slide = &self.robot.components.slides[id];
        let at = |s: &str| -> Result<Vector, SimulationError> {
            let c = connector(&self.robot, s)?;
            Ok(self.engine.sim.bodies[self.robot_physics.links[&c.body_id]]
                .position()
                .transform_point(c.position_body_m.into()))
        };
        let start = at(&slide.lower)?;
        let travel = (at(&slide.carriage)? - start).dot((at(&slide.upper)? - start).normalize());
        Ok((a + travel).clamp(a, b))
    }
}
