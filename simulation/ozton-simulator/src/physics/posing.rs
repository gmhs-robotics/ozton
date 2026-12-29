//! A manual joint drive in an isolated, chassis-fixed setup world.
//! Only the selected degree of freedom is driven. All other motion comes
//! from the normal contact, transmission, string, band and gravity solves.
mod observed;
use rapier3d_f64::prelude::{GenericJoint, JointAxis, MotorModel};

use super::{PHYSICS_TICK, PhysicsWorld};
use crate::{JointKind, SimRobotSpec, SimulationError, components::ComponentProfiles};

pub struct JointPreview {
    world: PhysicsWorld,
    index: usize,
    interval: f64,
}

impl JointPreview {
    pub fn new(robot: SimRobotSpec, joint: &str) -> Result<Self, SimulationError> {
        let index = robot
            .joints
            .iter()
            .position(|j| j.id == joint)
            .ok_or("Select a revolute joint.")?;
        let interval = robot.physics.fidelity.resolution().contacts.interval_ms() as f64
            * PHYSICS_TICK.as_secs_f64();
        let world = PhysicsWorld::clamped(robot)?;
        if world.robot_physics.hinges[index].is_none() {
            return Err("The selected joint has no physical connection.".into());
        }
        Ok(Self {
            world,
            index,
            interval,
        })
    }

    pub fn world(&self) -> &PhysicsWorld {
        &self.world
    }
    pub fn angle(&self) -> f64 {
        self.world.joints[self.index].position
    }
    pub fn capture(&self) -> Result<ComponentProfiles, SimulationError> {
        if let Some((name, _)) = self
            .world
            .robot_physics
            .cables
            .iter()
            .find(|(_, c)| c.state.broken)
        {
            return Err(format!(
                "{name} broke during motion. Discard the preview and check the route."
            )
            .into());
        }
        self.world.capture_start()
    }

    /// Advance one production contact interval. A velocity constraint lets
    /// impulse hinges cross ±π without wrapping a position motor's target.
    /// Stop at the requested angle or a travel limit, whichever comes first.
    pub fn advance(&mut self, target_rad: f64, speed_rad_s: f64) -> Result<bool, SimulationError> {
        if !target_rad.is_finite()
            || !speed_rad_s.is_finite()
            || speed_rad_s <= 0.
            || speed_rad_s * self.interval >= std::f64::consts::PI
        {
            return Err("Invalid joint target or preview speed.".into());
        }
        let JointKind::Revolute { limits_rad, .. } = self.world.robot.joints[self.index].kind;
        let target = limits_rad.map_or(target_rad, |[lo, hi]| target_rad.clamp(lo, hi));
        let velocity = ((target - self.angle()) / self.interval).clamp(-speed_rad_s, speed_rad_s);
        drive(
            self.world.hinge_motor(self.index)?,
            JointAxis::AngX,
            velocity,
        );
        self.world.step(self.interval, true);
        self.world.finish_step();
        if !self.angle().is_finite() {
            return Err("The joint position is invalid.".into());
        }
        // Half a tenth of a degree is the precision of the preview readout.
        Ok((target - self.angle()).abs() < 0.05_f64.to_radians())
    }
}

impl PhysicsWorld {
    fn hinge_motor(
        &mut self,
        index: usize,
    ) -> Result<&mut rapier3d_f64::prelude::GenericJoint, SimulationError> {
        let h = self
            .robot_physics
            .hinges
            .get(index)
            .and_then(Option::as_ref)
            .ok_or("Missing physical hinge")?;
        let sim = &mut self.engine.sim;
        let joint = if let Some(link) = h.native {
            &mut sim
                .multibody_joints
                .get_multibody_mut(link.multibody)
                .unwrap()
                .link_mut(link.id)
                .unwrap()
                .joint
                .data
        } else {
            &mut sim
                .impulse_joints
                .get_mut(h.impulse.ok_or("Missing hinge")?, true)
                .ok_or("Missing joint")?
                .data
        };
        Ok(joint)
    }
}

fn drive(joint: &mut GenericJoint, axis: JointAxis, velocity: f64) {
    joint
        .set_motor_model(axis, MotorModel::AccelerationBased)
        .set_motor_velocity(axis, velocity, f64::MAX);
}
