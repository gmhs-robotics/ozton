//! A manual joint drive in an isolated, chassis-fixed setup world.
//! Only the selected degree of freedom is driven. All other motion comes
//! from the normal contact, transmission, string, band and gravity solves.
mod observed {
    //! Temporary drives for the measured degrees of freedom in a clamped world.
    use rapier3d_f64::prelude::ImpulseJointHandle;

    use super::{GenericJoint, JointAxis, PhysicsWorld, SimulationError, drive};

    #[derive(Clone, Copy)]
    enum Axis {
        Shaft(usize),
        Slide(ImpulseJointHandle),
    }

    impl Axis {
        fn joint(
            self,
            world: &mut PhysicsWorld,
        ) -> Result<(&mut GenericJoint, JointAxis), SimulationError> {
            match self {
                Self::Shaft(i) => Ok((world.hinge_motor(i)?, JointAxis::AngX)),
                Self::Slide(h) => Ok((
                    &mut world
                        .engine
                        .sim
                        .impulse_joints
                        .get_mut(h, true)
                        .ok_or("Missing slide joint")?
                        .data,
                    JointAxis::LinX,
                )),
            }
        }
    }

    impl PhysicsWorld {
        /// Prescribe travel for one contact interval. Restore the original motor
        /// and damping on each constraint before processing the next interval.
        pub fn step_observed(
            &mut self,
            dt: f64,
            shafts: &[(usize, f64)],
            slides: &[(String, f64)],
        ) -> Result<(), SimulationError> {
            if !dt.is_finite() || dt <= 0. {
                return Err("Invalid observation interval".into());
            }
            let mut targets = Vec::with_capacity(shafts.len() + slides.len());
            for &(index, angle) in shafts {
                let state = self.joints.get(index).ok_or("Unknown observed shaft")?;
                // Impulse hinges unwrap the shortest arc. Split large corrections
                // across steps so the inferred direction stays unambiguous.
                let limit = std::f64::consts::FRAC_PI_2;
                let delta = (angle - state.position).clamp(-limit, limit);
                targets.push((Axis::Shaft(index), delta / dt));
            }
            for (id, position) in slides {
                let handle = *self
                    .robot_physics
                    .slides
                    .get(id)
                    .ok_or("Unknown observed slide")?;
                let [lo, hi] = self.robot.slide_limits(id)?;
                let delta = position.clamp(lo, hi) - self.slide_coordinate(id)?;
                targets.push((Axis::Slide(handle), delta / dt));
            }
            // Validate the whole batch before mutating any constraints.
            for &(axis, v) in &targets {
                if !v.is_finite() {
                    return Err("Invalid observed motion".into());
                }
                axis.joint(self)?;
            }
            let mut original = Vec::with_capacity(targets.len());
            for (axis, v) in targets {
                let (joint, dof) = axis.joint(self)?;
                original.push((axis, joint.motor_axes, joint.motors[dof as usize]));
                drive(joint, dof, v);
            }
            self.step(dt, false);
            self.finish_step();
            for (axis, axes, motor) in original.into_iter().rev() {
                let (joint, dof) = axis.joint(self)?;
                joint.motor_axes = axes;
                joint.motors[dof as usize] = motor;
            }
            if self.joints.iter().any(|j| !j.position.is_finite()) {
                return Err("Non-finite shaft position during reconstruction".into());
            }
            Ok(())
        }
    }
}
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
