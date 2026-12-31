//! Kinematic CAD links drive the same dynamic pieces and fixtures as a simulation.
//! Observations constrain the robot, so field impulses cannot change its measured path.
use std::collections::BTreeMap;

use rapier3d_f64::prelude::{Pose, RigidBodyHandle, RigidBodyType, Rotation, Vector};

use super::{PhysicsWorld, world};
use crate::{FieldRegistry, SimRobotSpec, SimulationError, competition, protocol::BodyPose};

pub struct ObservedField {
    world: PhysicsWorld,
    rest: BTreeMap<String, Pose>,
}

impl ObservedField {
    pub const MAX_INTERVAL_S: f64 = 0.25;

    pub fn new(robot: SimRobotSpec, layout: &str, pose: [f64; 3]) -> Result<Self, SimulationError> {
        let [x, y, heading] = pose;
        if !pose.into_iter().all(f64::is_finite) {
            return Err("Invalid field observation".into());
        }
        let rest = robot.poses_for(&robot.components)?;
        let (game, spec) = FieldRegistry::resolve(layout)?;
        let mut world = PhysicsWorld::from_parts(robot, game, spec, (x, y, heading), 0)
            .map_err(|error| error.to_string())?;
        for handle in world.robot_physics.links.values() {
            // Measured link transforms replace robot joints. Keep all field articulations.
            world
                .engine
                .sim
                .multibody_joints
                .remove_multibody_articulations(*handle, true);
            world
                .engine
                .sim
                .impulse_joints
                .remove_joints_attached_to_rigid_body(*handle);
            world.engine.sim.bodies[*handle]
                .set_body_type(RigidBodyType::KinematicPositionBased, true);
        }
        Ok(Self { world, rest })
    }

    pub fn world(&self) -> &PhysicsWorld {
        &self.world
    }

    /// A tracking gap gives no evidence about contacts along the missing path.
    /// Move only the measured links, without a kinematic sweep or a new field.
    pub fn reanchor(
        &mut self,
        pose: [f64; 3],
        bodies: Option<&BTreeMap<String, BodyPose>>,
    ) -> Result<(), SimulationError> {
        let targets = self.targets(pose, bodies)?;
        for (handle, _, target) in targets {
            let link = &mut self.world.engine.sim.bodies[handle];
            link.set_position(target, true);
        }
        self.world.read_chassis();
        Ok(())
    }

    fn targets(
        &self,
        pose: [f64; 3],
        bodies: Option<&BTreeMap<String, BodyPose>>,
    ) -> Result<Vec<(RigidBodyHandle, Pose, Pose)>, SimulationError> {
        if !pose.into_iter().all(f64::is_finite) {
            return Err("Invalid field observation".into());
        }
        let [x, y, heading] = pose;
        let chassis = Pose::from_parts(Vector::new(x, y, 0.), Rotation::from_rotation_z(heading));
        let world = &self.world;
        let mut targets = Vec::with_capacity(world.robot_physics.links.len());
        for (name, &handle) in &world.robot_physics.links {
            let local = if let Some(body) = bodies.and_then(|map| map.get(name)) {
                world::pose(
                    body.position_m.map(f64::from),
                    body.rotation_xyzw.map(f64::from),
                )
            } else if let Some(rest) = self.rest.get(name) {
                *rest
            } else {
                continue;
            };
            let target = chassis * local;
            let start = *world.engine.sim.bodies[handle].position();
            if !target.translation.is_finite() || !target.rotation.is_finite() {
                return Err("Invalid observed CAD pose".into());
            }
            targets.push((handle, start, target));
        }
        Ok(targets)
    }

    pub fn advance(
        &mut self,
        seconds: f64,
        pose: [f64; 3],
        bodies: Option<&BTreeMap<String, BodyPose>>,
        mode: competition::Snapshot,
    ) -> Result<(), SimulationError> {
        if !seconds.is_finite() || seconds <= 0. || seconds > Self::MAX_INTERVAL_S {
            return Err("Discontinuous field observations".into());
        }
        let targets = self.targets(pose, bodies)?;
        let world = &mut self.world;
        world.set_competition(mode);
        let interval = world
            .robot
            .physics
            .fidelity
            .resolution()
            .contacts
            .interval_ms() as f64
            / 1000.;
        let steps = (seconds / interval).ceil().max(1.) as usize;
        let dt = seconds / steps as f64;
        for index in 1..=steps {
            let fraction = index as f64 / steps as f64;
            for &(handle, start, target) in &targets {
                let next = Pose::from_parts(
                    start.translation.lerp(target.translation, fraction),
                    start.rotation.slerp(target.rotation, fraction),
                );
                world.engine.sim.bodies[handle].set_next_kinematic_position(next);
            }
            world
                .engine
                .step(dt, &world.robot_physics, world.field_impl.components());
            world.sim_time_s += dt;
            world.read_chassis();
            world.read_field();
            world.observe_game();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn observation_steps_drive_the_override_lift() {
        let robot = super::super::setup_tests::drivetrain();
        let pose = [0., -1.2, 0.];
        let mut field = ObservedField::new(robot, "override_match", pose).unwrap();
        let mode = competition::Snapshot::from_flags(competition::DRIVER);
        field.world.set_competition(mode);
        field
            .world
            .game_action(r#"{"loader":"north","lift":"up"}"#)
            .unwrap();
        for _ in 0..20 {
            field.advance(0.02, pose, None, mode).unwrap();
        }
        let score = field.world().evaluate_score().unwrap();
        let heights = score.state["loaders"]["heights_m"].as_array().unwrap();
        assert!(
            heights.iter().any(|height| height.as_f64().unwrap() > 0.20),
            "{heights:?}"
        );
    }

    #[test]
    fn measured_motion_drives_a_dynamic_field_without_rewriting_the_robot_pose() {
        let robot = super::super::setup_tests::drivetrain();
        let mut field = ObservedField::new(robot, "override_skills", [0., 0., 0.]).unwrap();
        let state = competition::Snapshot::from_flags(competition::DRIVER);
        let count = field.world().pieces.len();
        assert!(count > 0);
        field.advance(0.02, [0.01, 0., 0.], None, state).unwrap();
        assert!(
            (field.world().chassis.x_m - 0.01).abs() < 1e-6,
            "x={}",
            field.world().chassis.x_m
        );
        assert_eq!(field.world().wire_pieces().len(), count);
        assert!(field.world().evaluate_score().is_some());
        assert!(field.advance(1., [0.25, 0., 0.], None, state).is_err());
        let elapsed = field.world().sim_time_s;
        let pieces = field.world().wire_pieces();
        field.reanchor([0.25, 0., 0.], None).unwrap();
        assert_eq!(elapsed, field.world().sim_time_s);
        assert!(
            pieces
                .iter()
                .zip(field.world().wire_pieces())
                .all(|(a, b)| (a.x_m, a.y_m, a.z_m, a.quat_mq) == (b.x_m, b.y_m, b.z_m, b.quat_mq))
        );
        assert!((field.world().chassis.x_m - 0.25).abs() < 1e-6);
        field.advance(0.01, [0.25, 0., 0.], None, state).unwrap();
        assert!(field.world().chassis.vx_world_mps.abs() < 1e-6);
    }
}
