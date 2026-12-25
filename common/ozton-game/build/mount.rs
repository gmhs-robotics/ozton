//! Contact surfaces and axle travel of the symmetric Toggle brackets.
use super::*;

pub(super) fn measure(mesh: &Mesh, toggle: &mut Table, end: f64) -> Result<(), Error> {
    // Use the positive-X bracket so mirrored plates cannot tie.
    let right = |p: Point| p[0] > 0.;
    let [inside, outside] = mesh.plate(right, |p| p[0])?;
    let [rise, run] = slot(mesh, (inside + outside) / 2.)?;
    let [wall, _] = mesh.plate(right, |p| p[2])?;

    // The resting face of the three-sided extrusion is inclined 30 degrees.
    let (sin, cos) = std::f64::consts::FRAC_PI_6.sin_cos();
    let normal = |[_, y, z]: Point| cos * y - sin * z;
    let [bottom, top] = mesh.plate(right, normal)?;
    let mut axial = Vec::new();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &[x, y, z] in &mesh.points {
        if x > 0. && (normal([x, y, z]) - top).abs() < MICRON {
            axial.push(x);
            let outboard = -sin * y - cos * z;
            lo = lo.min(outboard);
            hi = hi.max(outboard);
        }
    }
    // The uninterrupted bearing surface ends at the first cutout.
    axial.sort_by(f64::total_cmp);
    axial.dedup_by(|a, b| (*a - *b).abs() < MICRON);
    let [start, stop, ..] = axial[..] else {
        return Err("missing toggle seat".into());
    };
    put(
        toggle,
        &[
            ("rise", rise),
            ("run", run),
            ("outboard_offset_m", wall),
            ("seat_thickness_m", top - bottom),
            ("seat_end_offset_m", end - (start + stop) / 2.),
            ("seat_half_length_m", (stop - start) / 2.),
            ("seat_outboard_offset_m", (hi + lo) / 2.),
            ("seat_half_width_m", (hi - lo) / 2.),
        ],
    )
}

fn slot(mesh: &Mesh, x: f64) -> Result<[f64; 2], Error> {
    // In the end plate section the contour nearest the axle is the slot.
    let mut segments: Vec<_> = mesh.segments(0, x).collect();
    let distance = |p: Point| p[1].hypot(p[2]);
    let first = segments
        .iter()
        .flatten()
        .copied()
        .min_by(|a, b| distance(*a).total_cmp(&distance(*b)))
        .ok_or("missing axle slot")?;
    let mut contour = vec![first];
    let mut directions = Vec::new();
    while let Some(i) = segments.iter().position(|ends| {
        ends.iter().any(|a| {
            contour
                .iter()
                .any(|b| (a[1] - b[1]).hypot(a[2] - b[2]) < MICRON)
        })
    }) {
        let [a, b] = segments.swap_remove(i);
        contour.extend([a, b]);
        let (dy, dz) = (b[1] - a[1], b[2] - a[2]);
        let len = dy.hypot(dz);
        if len > MICRON {
            directions.push([dy / len, dz / len]);
        }
    }
    // A capsule's minimum-area bounding rectangle has length equal to
    // travel plus diameter. Its long side gives the sliding direction.
    let span = |u: f64, v: f64| {
        let mut bounds = [f64::INFINITY, f64::NEG_INFINITY];
        for &[_, y, z] in &contour {
            let val = u * y + v * z;
            bounds = [bounds[0].min(val), bounds[1].max(val)];
        }
        bounds[1] - bounds[0]
    };
    let (_, travel) = directions
        .into_iter()
        .map(|[y, z]| {
            let (a, b) = (span(y, z), span(-z, y));
            let axis = if a > b { [y, z] } else { [-z, y] };
            (a * b, axis.map(|c| c.abs() * (a - b).abs()))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .ok_or("degenerate axle slot")?;
    Ok(travel)
}
