//! Build the collision and resting geometry from untransformed CAD halves.
use super::*;

#[path = "pin.rs"]
mod pin;

// Each hollow end uses this many convex wedges. Nesting must use the same apothem.
const CUP_WALL_SEGMENTS: usize = 12;
const CUP: [&str; 2] = ["cup_lower", "cup_upper"];
const PIN: [&str; 2] = ["pin_lower", "pin_upper"];

pub(super) fn measure(field: &Export) -> Result<String, Error> {
    let halves = |[lower, upper]: [&str; 2]| -> Result<_, Error> {
        Ok([field.get(lower)?, field.get(upper)?])
    };
    assemble(halves(CUP)?, halves(PIN)?)
}

fn assemble([lower, upper]: [&Mesh; 2], pin: [&Mesh; 2]) -> Result<String, Error> {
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
    // Sample the wall at the divider. Using the mid-height section here
    // fills the waist and changes both the taper and the contact on rollers.
    let [_, wall] = radial_range(lower.slice(1, -divider).chain(upper.slice(1, divider)))?;
    // The centre hole ends at the divider. Follow the outside of the
    // raised collar, which guides the tip of the pin into the socket.
    let bore = lower
        .points
        .iter()
        .chain(&upper.points)
        .filter(|p| p[1].abs() > divider + MICRON)
        .map(|[x, _, z]| x.hypot(*z))
        .min_by(f64::total_cmp)
        .ok_or("missing cup collar")?;
    if bore >= wall || wall >= outer || inner >= outer || bore >= inner {
        return Err("expected a hollow cup flaring out toward the rim".into());
    }
    if divider >= cup_half {
        return Err("cup divider covers the opening".into());
    }
    // The waist has three raised lobes. Sampling each radial edge of
    // the wall leaves the spaces between them available to intake rollers.
    let mut waist = [0.; CUP_WALL_SEGMENTS];
    for (i, radius) in waist.iter_mut().enumerate() {
        let angle = (i as f64 - 0.5) * std::f64::consts::TAU / CUP_WALL_SEGMENTS as f64;
        let (sin, cos) = angle.sin_cos();
        *radius = upper
            .plane_segments(|[x, _, z]| x * sin + z * cos)
            .filter_map(|[a, b]| {
                let t = (divider - a[1]) / (b[1] - a[1]);
                (0. ..=1.).contains(&t).then(|| {
                    let at = |i: usize| a[i] + t * (b[i] - a[i]);
                    at(0) * cos - at(2) * sin
                })
            })
            .max_by(f64::total_cmp)
            .ok_or("missing cup waist")?;
        if *radius <= bore {
            return Err("cup wall inside collar".into());
        }
    }
    let [lower, upper] = pin;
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
    let points: Vec<_> = points().collect();
    let (tilt, support) = pin::resting_pose(&points, pin_half)?;
    let sections = pin::sections([lower, upper], pin_half, tilt, support)?;
    // A wedge's flat face is closer to the axis than its corners.
    let apothem = (std::f64::consts::PI / CUP_WALL_SEGMENTS as f64).cos();
    // Split the radial approximation error evenly between a panel's
    // midpoint and corners. Use the very same surface for release checks.
    let scale = 2. / (1. + apothem);
    let apothem = apothem * scale;
    let offset = sections
        .iter()
        .map(|vertices| {
            nesting(
                vertices,
                [bore * apothem, inner * apothem],
                [divider, cup_half],
            )
        })
        .fold(0.0, f64::max);
    let mut code = constants(&[
        ("CUP_DIVIDER_HALF_THICKNESS_M", divider),
        ("CUP_PANEL_SCALE", scale),
        ("CUP_WALL_INNER_RADIUS_M", bore),
        ("CUP_WALL_OUTER_RADIUS_M", wall),
        ("CUP_HALF_LENGTH_M", cup_half),
        ("CUP_RADIUS_M", outer),
        ("CUP_RIM_INNER_RADIUS_M", inner),
        ("PIN_HALF_LENGTH_M", pin_half),
        ("PIN_RADIUS_M", stem),
        ("PIN_DIVIDER_RADIUS_M", flange),
        ("LYING_PIN_Z_M", support),
        ("LYING_PIN_TILT_DEG", tilt.to_degrees()),
        ("NESTED_PIN_CONTACT_M", offset),
    ])?;
    writeln!(
        code,
        "pub const CUP_WALL_SEGMENTS: usize = {CUP_WALL_SEGMENTS};"
    )?;
    writeln!(
        code,
        "pub const CUP_WAIST_M: [f64; CUP_WALL_SEGMENTS] = {waist:?};"
    )?;
    writeln!(code, "pub const CUP_NODES: [&str; 2] = {CUP:?};")?;
    writeln!(code, "pub const PIN_NODES: [&str; 2] = {PIN:?};")?;
    writeln!(code, "pub const PIN_HULLS: &[&[[f64; 3]]] = &[")?;
    for vertices in sections {
        writeln!(code, "    &{vertices:?},")?;
    }
    writeln!(code, "];")?;
    Ok(code)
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
