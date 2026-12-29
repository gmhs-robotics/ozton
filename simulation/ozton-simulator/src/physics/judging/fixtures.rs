//! A field mechanism has a finite travel and a force-limited actuator. Body
//! displacement is measured after solving, including stalls against a robot.
use rapier3d_f64::prelude::{
    ImpulseJointHandle, JointAxis, PrismaticJointBuilder, RigidBodyBuilder, RigidBodyHandle,
};

use super::*;

pub(super) struct Slide {
    body: RigidBodyHandle,
    joint: ImpulseJointHandle,
    target: f64,
    spec: SlideSpec,
}

impl PhysicsWorld {
    pub(super) fn install_slides(&mut self, specs: Vec<SlideSpec>) {
        let sim = &mut self.engine.sim;
        for spec in specs {
            let ground = sim.insert_body(RigidBodyBuilder::fixed());
            // The actuator supports the weight of the carriage.
            let body = sim.insert_body(
                RigidBodyBuilder::dynamic()
                    .gravity_scale(0.)
                    .soft_ccd_prediction(self.engine.ccd_prediction),
            );
            let guide = spec.guide.and_then(|index| {
                sim.colliders.iter().find_map(|(h, c)| {
                    (tag(c) == world::OBSTACLE + index as u128).then_some((h, *c.position()))
                })
            });
            if let Some((handle, at)) = guide {
                sim.colliders
                    .set_parent(handle, Some(ground), &mut sim.bodies);
                sim.colliders[handle].set_position_wrt_parent(at);
            }
            let handles: Vec<_> = sim
                .colliders
                .iter()
                .filter_map(|(h, c)| {
                    let i = u32::try_from(tag(c).checked_sub(world::OBSTACLE)?).ok()?;
                    spec.parts
                        .contains(&(i as usize))
                        .then_some((h, *c.position()))
                })
                .collect();
            // Apply force through the carriage mass center. A joint at field
            // origin gives the solver a long lever arm on a light mechanism.
            let center = handles.iter().map(|(_, at)| at.translation).sum::<Vector>()
                / handles.len().max(1) as f64;
            for (h, at) in handles {
                sim.colliders.set_parent(h, Some(body), &mut sim.bodies);
                let c = &mut sim.colliders[h];
                c.set_position_wrt_parent(at);
                c.set_position(at);
                c.set_mass(spec.mass_kg / spec.parts.len() as f64);
            }
            let w = spec.response_rad_s;
            let joint = sim.insert_impulse_joint(
                ground,
                body,
                PrismaticJointBuilder::new(Vector::Z)
                    .local_anchor1(center)
                    .local_anchor2(center)
                    .limits([0., spec.travel_m])
                    .contacts_enabled(false)
                    .motor_position(0., w * w, 2. * w)
                    .motor_max_force(spec.max_force_n),
            );
            self.judging.slides.push(Slide {
                body,
                joint,
                target: 0.,
                spec,
            });
            self.judging.slide_m.push(0.);
        }
    }

    pub(super) fn read_slides(&mut self) {
        for (i, s) in self.judging.slides.iter().enumerate() {
            self.judging.slide_m[i] = self.engine.sim.bodies[s.body].translation().z;
        }
    }

    /// Stream moving field geometry more frequently than settled scores.
    pub fn field_in_motion(&self) -> bool {
        self.judging
            .slides
            .iter()
            .any(|s| self.engine.sim.bodies[s.body].linvel().z.abs() > 0.005)
            || self
                .toggles
                .iter()
                .any(|t| t.angular_speed_radps.abs() > 0.05)
    }

    pub(super) fn drive_slides(&mut self, judge: &dyn Referee) {
        for (i, s) in self.judging.slides.iter_mut().enumerate() {
            let target = judge.slide_target(i).clamp(0., s.spec.travel_m);
            if target != s.target {
                s.target = target;
                let w = s.spec.response_rad_s;
                self.engine
                    .sim
                    .impulse_joints
                    .get_mut(s.joint, true)
                    .expect("installed slide")
                    .data
                    .set_motor_position(JointAxis::LinX, target, w * w, 2. * w);
            }
        }
    }
}
