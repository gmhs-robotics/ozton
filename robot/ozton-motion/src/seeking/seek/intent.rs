//! Reference geometry for direct commands, in the registered field frame.
use super::*;

pub(super) fn log_motion_target(label: &'static str, start: Pose, target: &DifferentialTarget) {
    let (tx, ty, th, radius_m, sweep_rad) = match *target {
        DifferentialTarget::TurnBy {
            start: origin,
            sweep,
        } => (
            start.position.x,
            start.position.y,
            wrap_heading(origin + sweep).value,
            0.,
            sweep.value,
        ),
        DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
            (start.position.x, start.position.y, heading.value, 0.0, 0.0)
        }
        DifferentialTarget::TurnToPoint { target } => {
            let heading = bearing(target - start.position).value;
            (target.x, target.y, heading, 0.0, 0.0)
        }
        DifferentialTarget::DriveToPoint {
            target, reverse, ..
        } => {
            let b = bearing(target - start.position);
            let h = if reverse {
                wrap_heading(b + qty!(180 deg)).value
            } else {
                b.value
            };
            (target.x, target.y, h, 0.0, 0.0)
        }
        DifferentialTarget::DriveToPose { target, .. } => (
            target.position.x,
            target.position.y,
            target.heading.value,
            0.0,
            0.0,
        ),
        DifferentialTarget::DriveDistance {
            meters, heading, ..
        } => {
            let h = heading.unwrap_or(start.heading);
            let end = start.position + direction(h) * meters.value;
            (end.x, end.y, h.value, 0.0, 0.0)
        }
        DifferentialTarget::DriveArc { radius, sweep, .. } => {
            // direction(h) = (-sin(h), cos(h)); left normal = (-cos(h), -sin(h)).
            let sign = if sweep.value >= 0.0 { 1.0 } else { -1.0 };
            let r = radius.value * sign;
            let (s0, c0) = start.heading.value.sin_cos();
            let cx = start.position.x - c0 * r;
            let cy = start.position.y - s0 * r;
            let h1 = start.heading.value + sweep.value;
            let (s1, c1) = h1.sin_cos();
            let ex = cx + c1 * r;
            let ey = cy + s1 * r;
            (ex, ey, h1, radius.value, sweep.value)
        }
    };
    log_fields!(
        Debug,
        "MOTION_TARGET",
        [
            ("command", Value::Text(label)),
            ("start_x_m", Value::measurement(start.position.x)),
            ("start_y_m", Value::measurement(start.position.y)),
            ("start_heading_rad", Value::measurement(start.heading.value)),
            ("target_x_m", Value::measurement(tx)),
            ("target_y_m", Value::measurement(ty)),
            ("target_heading_rad", Value::measurement(th)),
            ("radius_m", Value::measurement(radius_m)),
            ("sweep_rad", Value::measurement(sweep_rad)),
        ]
    );
}
