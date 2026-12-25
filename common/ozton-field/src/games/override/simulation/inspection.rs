//! Inspection of modeled geometry and the declared mechanical graph.

use crate::{override_game::rules::Rules, simulation::field::judging::*};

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
pub(crate) fn inspect(robot: Inspection) -> Vec<Finding> {
    use Decision::*;
    let mut findings = Vec::new();
    let Inspection {
        bounds,
        total_w: total,
        drive_w: base,
        raised_w: raised,
        incomplete,
    } = robot;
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
        record("R3", Review, "No solid robot geometry".into());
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
