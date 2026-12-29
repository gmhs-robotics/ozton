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
