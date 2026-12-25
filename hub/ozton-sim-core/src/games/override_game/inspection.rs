//! Inspection of modeled geometry and the declared mechanical graph.
use std::collections::HashSet;

use ozton_field::override_game::rules::Rules;

use crate::{ColliderSurface, SimRobotSpec, field::judging::*};

pub(super) const START: f64 = Rules::STARTING_SPAN_M;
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
pub(crate) fn inspect(robot: &SimRobotSpec) -> Vec<Finding> {
    use Decision::*;
    let mut findings = Vec::new();
    let bounds = starting_bounds(robot);
    let mut record = |rule: &str, decision, message: String| {
        findings.push(Finding {
            mark: bounds.and_then(|bounds| {
                if rule == "R3" {
                    return Some(Mark::sizing(bounds, [START; 3]).labeled("Starting size"));
                }
                let label = match (rule, decision) {
                    ("R10", Fail | Review) => "Declared motor power",
                    ("R11", Fail | Review) => "Drivetrain motor power",
                    _ => return None,
                };
                Some(Mark::contact(bounds.top()).labeled(label))
            }),
            rule: rule.into(),
            decision,
            message,
            time_s: 0.,
            phase: Phase::Disabled,
        });
    };
    if let Some(Envelope {
        span_m: [x, y, z], ..
    }) = bounds
    {
        record(
            "R3",
            if z > START + 1e-9 {
                Fail
            } else {
                horizontal(x.max(y), START, Fail)
            },
            format!(
                "Modeled size {:.1} × {:.1} × {:.1} mm ({:.1} mm limit)",
                x * 1000.,
                y * 1000.,
                z * 1000.,
                START * 1000.,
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
        let watts = motor.gearset.max_power_w();
        total += watts;
        match motor.joint_id.as_deref() {
            Some(j) if drive.contains(j) => base += watts,
            Some(j) if wheels.contains(j) => raised += watts,
            None => incomplete = true,
            _ => {}
        }
    }
    let total_limit = Rules::TOTAL_MOTOR_LIMIT_W;
    let drivetrain_limit = Rules::DRIVETRAIN_MOTOR_LIMIT_W;
    record(
        "R10",
        if total > total_limit {
            Fail
        } else if total == 0. {
            Review
        } else {
            Pass
        },
        format!("Declared motors {total} W / {total_limit} W"),
    );
    record(
        "R11",
        if base > drivetrain_limit {
            Fail
        } else if incomplete || base == 0. || base + raised > drivetrain_limit {
            Review
        } else {
            Pass
        },
        format!(
            "Floor wheel motors {base} W / {drivetrain_limit} W. Raised wheel motors {raised} W. Verify deployable and shared drives."
        ),
    );
    record(
        "R2",
        Review,
        "Verify parts, wiring, battery, plates, safety and legal configurations in person.".into(),
    );
    findings
}

fn starting_bounds(robot: &SimRobotSpec) -> Option<Envelope> {
    use crate::physics::{pose, world::collider};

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
