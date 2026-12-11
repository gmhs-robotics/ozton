/// Bound lateral acceleration of a differential wheel command while preserving
/// curvature. The same bound is needed after independent linear/yaw slew.
pub(super) fn limit_lateral_acceleration(
    wheels: [f64; 2],
    track_width: f64,
    maximum: f64,
) -> [f64; 2] {
    let linear = (wheels[0] + wheels[1]) * 0.5;
    let angular = (wheels[1] - wheels[0]) / track_width;
    let lateral = (linear * angular).abs();
    if lateral <= maximum {
        return wheels;
    }
    let scale = (maximum / lateral).sqrt();
    wheels.map(|speed| speed * scale)
}

/// Limit the growing component of a slew-limited command rather than
/// abruptly scaling both components. If the previous and desired twists
/// are feasible, at most one component can grow into an infeasible region.
/// Reducing its change preserves the linear, yaw and wheel slew bounds.
pub(super) fn limit_transition(
    previous: [f64; 2],
    candidate: [f64; 2],
    width: f64,
    wheel_maximum: f64,
    lateral_maximum: f64,
) -> [f64; 2] {
    let previous_v = (previous[0] + previous[1]) * 0.5;
    let mut v = (candidate[0] + candidate[1]) * 0.5;
    let mut w = (candidate[1] - candidate[0]) / width;
    let half = width * 0.5;
    if v.abs() > previous_v.abs() {
        let maximum = (wheel_maximum - w.abs() * half)
            .max(0.0)
            .min(lateral_maximum / w.abs());
        v = v.clamp(-maximum, maximum);
    } else {
        let maximum = ((wheel_maximum - v.abs()) / half)
            .max(0.0)
            .min(lateral_maximum / v.abs());
        w = w.clamp(-maximum, maximum);
    }
    [v - w * half, v + w * half]
}
