use super::*;

#[path = "pin.rs"]
mod pin;

pub(super) fn measure(field: &Export, initial: &mut Table, parts: &mut Files) -> Result<(), Error> {
    let cup = part(parts, "cup")?;
    let [lower, upper] = nodes(field, cup)?;
    let cup_half = half_length(lower, upper)?;
    // Both halves have a central hole. Its innermost edge is the
    // bearing face of the divider, which we model as a solid disk.
    let edge = |mesh: &Mesh| {
        let radius = |p: &Point| p[0].hypot(p[2]);
        mesh.points
            .iter()
            .min_by(|a, b| radius(a).total_cmp(&radius(b)))
            .map(|p| p[1])
            .ok_or("empty cup half")
    };
    let divider = (edge(upper)? - edge(lower)?) / 2.;
    let [inner, outer] = radial_range(
        lower
            .points
            .iter()
            .chain(&upper.points)
            .copied()
            .filter(|p| (p[1].abs() - cup_half).abs() < MICRON),
    )?;
    let [bore, wall] = radial_range(
        lower
            .slice(1, -cup_half / 2.)
            .chain(upper.slice(1, cup_half / 2.)),
    )?;
    if bore >= wall || wall >= outer || inner >= outer || bore >= inner {
        return Err("expected a hollow cup flaring out toward the rim".into());
    }
    put(
        cup,
        &[
            ("divider_half_thickness_m", divider),
            ("wall_inner_radius_m", bore),
            ("wall_outer_radius_m", wall),
            ("half_length_m", cup_half),
            ("radius_m", outer),
            ("rim_inner_radius_m", inner),
        ],
    )?;

    let segments = cup
        .get("wall_segments")
        .and_then(Value::as_integer)
        .filter(|n| *n >= 3)
        .ok_or("cup needs at least three wall segments")?;
    if divider >= cup_half {
        return Err("cup divider covers the opening".into());
    }
    let pin = part(parts, "pin")?;
    let [lower, upper] = nodes(field, pin)?;
    let pin_half = half_length(lower, upper)?;
    // The optical and scoring models use the tapered stem's midsection.
    // Collision and release checks also need the wider flange.
    let stem = radial_range(
        lower
            .slice(1, -pin_half / 2.)
            .chain(upper.slice(1, pin_half / 2.)),
    )?[1];
    let points = || lower.points.iter().chain(&upper.points).copied();
    let flange = radial_range(points())?[1];
    put(
        pin,
        &[
            ("half_length_m", pin_half),
            ("radius_m", stem),
            ("divider_radius_m", flange),
        ],
    )?;
    let points: Vec<_> = points().collect();
    let (tilt, support) = pin::resting_pose(&points, pin_half)?;
    put(
        initial,
        &[
            ("lying_pin_z_m", support),
            ("lying_pin_tilt_deg", tilt.to_degrees()),
        ],
    )?;
    let vertices = pin::pin_support(&points, pin_half, tilt, support)?;
    // A wedge's flat face is closer to the axis than its corners.
    let apothem = (std::f64::consts::PI / segments as f64).cos();
    let offset = nesting(
        &vertices,
        [bore * apothem, inner * apothem],
        [divider, cup_half],
    );
    let clearance = number(initial, "nested_pin_clearance_m")?;
    if clearance < 0. {
        return Err("negative nested pin clearance".into());
    }
    put(initial, &[("nested_pin_offset_m", offset + clearance)])?;
    if pin
        .insert("hull".into(), Value::try_from(vertices)?)
        .is_some()
    {
        return Err("pin.hull is computed from CAD".into());
    }

    Ok(())
}

fn half_length(lower: &Mesh, upper: &Mesh) -> Result<f64, Error> {
    let bottom = lower.range(|p| p[1])[0];
    let top = upper.range(|p| p[1])[1];
    if (bottom + top).abs() > MICRON || bottom >= 0. {
        return Err("expected a piece centered vertically on its divider".into());
    }
    Ok((top - bottom) / 2.)
}

// Bound the rotating pin by its convex radial profile. For both possible
// orientations, the required separation is depth plus cup surface height.
// This is piecewise linear, so its maximum occurs at a vertex or where an
// edge crosses the bore or rim radius. Testing all chords includes every
// hull edge without needing a second convex hull implementation.
fn nesting(vertices: &[Point], [bore, rim]: [f64; 2], [divider, top]: [f64; 2]) -> f64 {
    let profile: Vec<_> = vertices
        .iter()
        .map(|[x, y, z]| (x.hypot(*y), z.abs()))
        .collect();
    let mut separation = 0_f64;
    for &(r, depth) in &profile {
        let t = ((r - bore) / (rim - bore)).clamp(0., 1.);
        separation = separation.max(depth + divider + t * (top - divider));
        for &(s, other) in &profile {
            for (radius, height) in [(bore, divider), (rim, top)] {
                if r < radius && radius < s {
                    separation =
                        separation.max(height + depth + (other - depth) * (radius - r) / (s - r));
                }
            }
        }
    }
    separation
}
