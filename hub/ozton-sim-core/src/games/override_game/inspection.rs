//! Inspection of modeled geometry and the declared mechanical graph.
use std::collections::HashSet;

use super::referee::Judge;
use crate::{
    ColliderSurface, SimRobotSpec,
    field::{RobotScorePose, judging::*},
};

pub(super) const START: f64 = 0.4572;
// A span beyond the square's diagonal cannot fit at any yaw. In the
// intermediate range a rotated sizing box may fit, so request inspection.
pub(super) fn horizontal(span: f64, limit: f64, excess: Decision) -> Decision {
    if span > limit * std::f64::consts::SQRT_2 + 1e-9 {
        excess
    } else if span > limit + 1e-9 {
        Decision::Review
    } else {
        Decision::Pass
    }
}
pub(super) fn inspect(judge: &mut Judge, robot: &SimRobotSpec, r: &RobotScorePose) {
    use Decision::*;
    let mut record = |rule: &str, decision, message: String| {
        judge.findings.push(Finding {
            mark: None,
            rule: rule.into(),
            decision,
            message,
            time_s: 0.,
            phase: Phase::Disabled,
        });
    };
    if let Some([x, y, z]) = r.size_m {
        record(
            "R3",
            if z > START + 1e-9 {
                Fail
            } else {
                horizontal(x.max(y), START, Fail)
            },
            format!(
                "Modeled size {:.1} × {:.1} × {:.1} mm (457.2 mm limit)",
                x * 1000.,
                y * 1000.,
                z * 1000.
            ),
        );
    } else {
        record("R3", Review, "No solid robot geometry".into())
    }

    let drive = wheel_paths(robot, true);
    let wheels = wheel_paths(robot, false);
    let mut raised = 0.;
    let mut total = 0.;
    let mut base = 0.;
    let mut incomplete = false;
    for motor in &robot.motors {
        let watts = if motor.gearset.is_exp() { 5.5 } else { 11. };
        total += watts;
        match motor.joint_id.as_deref() {
            Some(j) if drive.contains(j) => base += watts,
            Some(j) if wheels.contains(j) => raised += watts,
            None => incomplete = true,
            _ => {}
        }
    }
    record(
        "R10",
        if total > 88. {
            Fail
        } else if total == 0. {
            Review
        } else {
            Pass
        },
        format!("Declared motors {total} W / 88 W"),
    );
    record(
        "R11",
        if base > 55. {
            Fail
        } else if incomplete || base == 0. || base + raised > 55. {
            Review
        } else {
            Pass
        },
        format!(
            "Floor wheel motors {base} W / 55 W. Raised wheel motors {raised} W. Verify deployable and shared drives."
        ),
    );
    record(
        "R2",
        Review,
        "Verify parts, wiring, battery, plates, safety and legal configurations in person.".into(),
    );
}

// A powered wheel can be a raised roller. Use the solver's assembled shape
// at the initial pose, and flag other powered wheels for mechanism review.
fn wheel_paths(robot: &SimRobotSpec, grounded: bool) -> HashSet<&str> {
    use crate::physics::{CONTACT_TOLERANCE_M, pose, world::collider};

    let mut drive = HashSet::new();
    for body in &robot.bodies {
        let at = pose(body.initial_pos_local_m, body.initial_quat_xyzw);
        if body.colliders.iter().any(|c| {
            if c.is_sensor || !matches!(c.surface, ColliderSurface::AnisotropicWheel { .. }) {
                return false;
            }
            let local = pose(c.local_pos_m, c.local_quat_xyzw);
            !grounded
                || collider(&c.shape, at * local).build().compute_aabb().mins.z
                    <= CONTACT_TOLERANCE_M
        }) {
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
        for link in &robot.connections {
            if drive.contains(link.joint_a.as_str()) || drive.contains(link.joint_b.as_str()) {
                drive.extend([link.joint_a.as_str(), link.joint_b.as_str()]);
            }
        }
        if drive.len() == before {
            break;
        }
    }
    drive
}
