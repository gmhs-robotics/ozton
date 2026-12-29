//! Closed contact solids for the guide and the sliding chute.
use super::*;

// Model the folded sheet as solids. The display mesh also has vinyl graphics,
// screw holes and coincident edges, all of which snag a sliding rim.
pub(super) fn chute(fixtures: &Export, code: &mut String) -> Result<(), Error> {
    let body = fixtures.get("loader_body_clear")?;
    let handle = fixtures.get("loader_body_graphite")?;
    let front = body
        .slice(0, 0.)
        .map(|p| -p[2])
        .filter(|&y| y > 0.)
        .min_by(f64::total_cmp)
        .ok_or("missing loader front")?;
    let sill = body
        .slice(0, 0.)
        .filter(|p| p[2] < 0.)
        .map(|p| p[1])
        .min_by(f64::total_cmp)
        .ok_or("missing loader sill")?;
    let toe = body
        .points
        .iter()
        .filter(|p| p[1] < sill - MICRON)
        .map(|p| -p[2])
        .max_by(f64::total_cmp)
        .ok_or("missing loader feet")?;
    // Split at the sill so the hull cannot bridge the cutout under the mouth.
    let rear = -body.range(|p| p[2])[0];
    let bend = body
        .points
        .iter()
        .filter(|p| p[2] > rear)
        .map(|p| p[1])
        .min_by(f64::total_cmp)
        .ok_or("missing handle tabs")?;
    let points: Vec<_> = body
        .points
        .iter()
        .copied()
        .chain(body.slice(1, sill))
        .chain(body.slice(2, front))
        .collect();
    writeln!(code, "const CHUTE: &[&[[f64; 3]]] = &[")?;
    panel(code, &points, |_, y, _| y >= front - MICRON)?;
    // Keep the slanted side faces tangent to the clear sheet. A convex
    // hull through vertices of the front bend would cut into the opening.
    for sign in [-1., 1.] {
        let inner = |back| {
            body.slice(2, back)
                .map(|p| sign * p[0])
                .filter(|&x| x > 0.)
                .min_by(f64::total_cmp)
                .ok_or("missing loader wall")
        };
        let width = inner(0.)?;
        let taper = (width - inner(-front / 2.)?) / (front / 2.);
        panel(code, &points, |x, y, z| {
            x * sign >= width - taper * y - MICRON
                && y < front - MICRON
                && (y >= -front - MICRON || z < bend)
                && z >= sill - MICRON
        })?;
        panel(code, &points, |x, y, z| {
            x * sign > 0. && y <= toe + MICRON && z <= sill + MICRON
        })?;
        panel(code, &points, |x, y, z| {
            x * sign > 0. && y <= -front + MICRON && z >= bend
        })?;
    }
    panel(code, &handle.points, |_, _, _| true)?;
    writeln!(code, "];")?;
    Ok(())
}

fn panel(
    code: &mut String,
    points: &[Point],
    accept: impl Fn(f64, f64, f64) -> bool,
) -> Result<(), Error> {
    let mut vertices: Vec<_> = points
        .iter()
        .filter_map(|&[x, z, back]| accept(x, -back, z).then_some([x, -back, z]))
        .collect();
    vertices.sort_by_key(|p| p.map(|v| (v / MICRON).round() as i64));
    vertices.dedup();
    if vertices.len() < 4 {
        return Err("empty loader panel".into());
    }
    writeln!(code, "    &{vertices:?},")?;
    Ok(())
}

// The stationary guide is a channel with two pairs of mounting bolts.
// Keep its back separate from the returns so the mouth stays open.
pub(super) fn rail(fixtures: &Export, code: &mut String) -> Result<(), Error> {
    let mount = fixtures.get("loader_rail_mount")?;
    let bolts = fixtures.get("loader_rail_steel")?;
    let [front, _] = mount.plate(|_| true, |p| p[2])?;
    let [low, high] = bolts.range(|p| p[1]);
    let split = (low + high) / 2.;
    writeln!(code, "const RAIL: &[&[[f64; 3]]] = &[")?;
    panel(code, &mount.points, |_, y, _| y <= -front + MICRON)?;
    for sign in [-1., 1.] {
        panel(code, &mount.points, |x, y, _| {
            x * sign > 0. && y > -front + MICRON
        })?;
        for upper in [false, true] {
            panel(code, &bolts.points, |x, _, z| {
                x * sign > 0. && (z > split) == upper
            })?;
        }
    }
    writeln!(code, "];")?;
    Ok(())
}
