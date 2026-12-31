//! Read the assembled robot without applying game rules.
use std::collections::HashSet;

use ozton_game::simulation::field::judging::{Envelope, Inspection, RobotModel};

use crate::{ColliderSurface, SimRobotSpec};

impl RobotModel for SimRobotSpec {
    fn inspection(&self) -> Inspection {
        let robot = self;
        let drive = wheel_paths(robot, true);
        let wheels = wheel_paths(robot, false);
        let mut raised = 0.;
        let mut total = 0.;
        let mut base = 0.;
        let mut incomplete = false;
        for motor in &robot.motors {
            let watts = motor.gearset.max_power_w();
            total += watts;
            match motor.joint_id.as_deref() {
                Some(j) if drive.contains(j) => base += watts,
                Some(j) if wheels.contains(j) => raised += watts,
                None => incomplete = true,
                _ => {}
            }
        }

        Inspection {
            bounds: starting_bounds(robot),
            total_w: total,
            drive_w: base,
            raised_w: raised,
            incomplete,
        }
    }
}

fn starting_bounds(robot: &SimRobotSpec) -> Option<Envelope> {
    use ozton_rigid_body::{collider, pose};

    let bounds = robot.bodies.iter().flat_map(|body| {
        let body_pose = pose(body.initial_pos_local_m, body.initial_quat_xyzw);
        body.colliders
            .iter()
            .filter(|c| !c.is_sensor)
            .map(move |c| {
                let local = pose(c.local_pos_m, c.local_quat_xyzw);
                collider(&c.shape, body_pose * local).build().compute_aabb()
            })
    });
    let bounds = bounds
        .reduce(|a, b| rapier3d_f64::prelude::Aabb::new(a.mins.min(b.mins), a.maxs.max(b.maxs)))?;
    let center = bounds.center();
    Some(Envelope {
        base_m: [center.x, center.y, bounds.mins.z],
        span_m: (bounds.maxs - bounds.mins).to_array(),
        yaw_rad: 0.,
    })
}

// A powered wheel can be a raised roller. Use the solver's assembled shape
// at the initial pose, and flag other powered wheels for mechanism review.
fn wheel_paths(robot: &SimRobotSpec, grounded: bool) -> HashSet<&str> {
    let mut drive = HashSet::new();
    for body in &robot.bodies {
        if body.wheel_radius(grounded).is_some() {
            drive.extend(
                robot
                    .joints
                    .iter()
                    .filter(|j| j.child_body == body.id)
                    .map(|j| j.id.as_str()),
            );
        }
    }
    loop {
        let before = drive.len();
        for link in &robot.couplings {
            let [Some(first), Some(second)] =
                [link.joint_a, link.joint_b].map(|index| robot.joints.get(index))
            else {
                continue;
            };
            if drive.contains(first.id.as_str()) || drive.contains(second.id.as_str()) {
                drive.extend([first.id.as_str(), second.id.as_str()]);
            }
        }
        if drive.len() == before {
            break;
        }
    }
    drive
}

impl crate::BodySpec {
    /// Radius of a physical rolling surface, excluding raised mechanism
    /// rollers when estimating wheel travel from the chassis trajectory.
    pub fn wheel_radius(&self, grounded: bool) -> Option<f64> {
        use ozton_rigid_body::{CONTACT_TOLERANCE_M, collider, pose};
        let at = pose(self.initial_pos_local_m, self.initial_quat_xyzw);
        self.colliders.iter().find_map(|c| {
            let ColliderSurface::AnisotropicWheel { radius_m, .. } = c.surface else {
                return None;
            };
            let local = pose(c.local_pos_m, c.local_quat_xyzw);
            (!c.is_sensor
                && (!grounded
                    || collider(&c.shape, at * local).build().compute_aabb().mins.z
                        <= CONTACT_TOLERANCE_M))
                .then_some(radius_m)
        })
    }
}
