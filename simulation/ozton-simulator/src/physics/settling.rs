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
        let mut world = Self::new(robot, "empty", (0., 0., 0.), 1).map_err(|e| e.to_string())?;
        let chassis = world.robot_physics.chassis;
        world.engine.sim.bodies[chassis].set_body_type(RigidBodyType::Fixed, true);
        for _ in 0..ticks {
            world.step(super::PHYSICS_TICK.as_secs_f64(), true);
        }
        world.finish_step();
        let mut result = world.robot.components.clone();
        for b in &world.robot.bodies {
            if b.is_chassis
                || world.robot.joints.iter().any(|j| j.child_body == b.id)
                || result
                    .slides
                    .values()
                    .any(|s| connector(&world.robot, &s.carriage).is_ok_and(|c| c.body_id == b.id))
            {
                continue;
            }
            let p = world.engine.sim.bodies[world.robot_physics.links[&b.id]].position();
            result.start_free_bodies.insert(
                b.id.clone(),
                crate::components::FreeBodyPose {
                    position_m: p.translation.to_array(),
                    rotation_xyzw: p.rotation.to_array(),
                },
            );
        }
        for (joint, state) in world.robot.joints.iter().zip(&world.joints) {
            let crate::JointKind::Revolute { limits_rad, .. } = joint.kind;
            let angle = limits_rad.map_or(state.position, |[a, b]| state.position.clamp(a, b));
            result.start_joints_rad.insert(joint.id.clone(), angle);
        }
        for (id, slide) in &result.slides {
            let [a, b] = world.robot.slide_limits(id)?;
            let at = |s: &str| -> Result<Vector, SimulationError> {
                let c = connector(&world.robot, s)?;
                Ok(
                    world.engine.sim.bodies[world.robot_physics.links[&c.body_id]]
                        .position()
                        .transform_point(c.position_body_m.into()),
                )
            };
            let start = at(&slide.lower)?;
            let travel =
                (at(&slide.carriage)? - start).dot((at(&slide.upper)? - start).normalize());
            result
                .start_slides_m
                .insert(id.clone(), (a + travel).clamp(a, b));
        }
        for (id, cable) in &mut result.cables {
            let installed = &world.robot_physics.cables[id];
            if installed.state.unresolved {
                return Err(format!("Cannot resolve string {id} at the settled pose.").into());
            }
            installed.save_contacts(cable);
        }
        Ok(result)
    }
}
