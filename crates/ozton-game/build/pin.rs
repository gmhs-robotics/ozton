//! Pin support points and equilibrium on a flat tile.
use super::*;

// Find the supporting line common to the flange and the upper tip of a
// sideways pin. As tilt increases, the tip moves down relative to the
// flange. Yaw about field Z does not change either support height.
pub(super) fn resting_pose(points: &[Point], half: f64) -> Result<(f64, f64), Error> {
    let support = |angle: f64| {
        let (sin, cos) = angle.sin_cos();
        let mut depth = [f64::NEG_INFINITY; 2];
        for &[_, y, z] in points {
            let tip = usize::from(y > half / 2.);
            depth[tip] = depth[tip].max(z * sin - y * cos);
        }
        depth
    };
    let (mut lo, mut hi) = (std::f64::consts::FRAC_PI_2, std::f64::consts::PI);
    while hi - lo > f64::EPSILON * hi {
        let angle = lo.midpoint(hi);
        let [flange, tip] = support(angle);
        if tip > flange {
            hi = angle;
        } else {
            lo = angle;
        }
    }
    let [flange, tip] = support(lo);
    if (flange - tip).abs() > MICRON {
        return Err("pin cannot rest on its flange and tip".into());
    }
    Ok((lo, flange.max(tip)))
}

// Reduce the pin to a small convex proxy. Sample support in both axial
// directions, around the flange and at the computed resting tilt.
// Export simulator coordinates (right, forward, up).
fn pin_support(
    points: &[Point],
    [bottom, top]: [f64; 2],
    tilt: f64,
    support_height: f64,
) -> Result<Vec<Point>, Error> {
    // Keep the exact resting supports and sample both end polygons in
    // matching directions. Mesh cuts contain hundreds of internal vertices.
    let (sin, cos) = tilt.sin_cos();
    let mut hull: Vec<_> = points
        .iter()
        .copied()
        .filter(|p| (p[2] * sin - p[1] * cos - support_height).abs() < MICRON)
        .map(|[x, y, z]| [x, -z, y])
        .collect();
    let mut support = |[dx, dy, dz]: Point, cut: Option<f64>| -> Result<(), Error> {
        let dot = |[x, y, z]: Point| x * dx + y * dy + z * dz;
        let [x, y, z] = points
            .iter()
            .copied()
            .filter(|p| cut.is_none_or(|y| (p[1] - y).abs() < MICRON))
            .max_by(|a, b| dot(*a).total_cmp(&dot(*b)))
            .ok_or("empty pin geometry")?;
        let vertex = [x, -z, y];
        if !hull.contains(&vertex) {
            hull.push(vertex);
        }
        Ok(())
    };
    const SIDES: usize = 16;
    for i in 0..SIDES {
        let (x, z) = (std::f64::consts::TAU * i as f64 / SIDES as f64).sin_cos();
        for cut in [None, Some(bottom), Some(top)] {
            support([x, 0., z], cut)?;
        }
        for sign in [-1., 1.] {
            support([x, sign, z], None)?;
        }
    }
    Ok(hull)
}

/// Split the pin at the recessed shoulders that a single convex hull bridges.
/// Match the adjoining hulls on each cut plane so no section overlaps another.
pub(super) fn sections(
    halves: [&Mesh; 2],
    half: f64,
    tilt: f64,
    support: f64,
) -> Result<Vec<Vec<Point>>, Error> {
    let points = || halves.iter().flat_map(|mesh| mesh.points.iter().copied());
    let section = |height| halves.iter().flat_map(move |mesh| mesh.slice(1, height));
    let recess = |side: f64, start: f64| -> Result<f64, Error> {
        let mut depths: Vec<_> = points()
            .map(|p| side * p[1])
            .filter(|&depth| (start..half).contains(&depth))
            .collect();
        depths.sort_by(f64::total_cmp);
        depths.dedup_by(|a, b| (*a - *b).abs() < MICRON);
        let profile: Vec<_> = depths
            .into_iter()
            .filter_map(|depth| {
                let radius = section(side * depth)
                    .map(|[x, _, z]| x.hypot(z))
                    .max_by(f64::total_cmp)?;
                Some((depth, radius))
            })
            .collect();
        // The upper convex envelope gives the maximum radius the proxy
        // would allow at each depth. Cut where that error is greatest.
        let mut envelope = Vec::<(f64, f64)>::new();
        for &(d, r) in &profile {
            while let [.., (a, x), (b, y)] = envelope.as_slice() {
                if (y - x) * (d - b) > (r - y) * (b - a) {
                    break;
                }
                envelope.pop();
            }
            envelope.push((d, r));
        }
        let mut recess = None;
        let mut samples = profile.iter().copied().peekable();
        for pair in envelope.windows(2) {
            let [(a, x), (b, y)] = [pair[0], pair[1]];
            while let Some((d, r)) = samples.next_if(|&(d, _)| d <= b) {
                let deficit = x + (y - x) * (d - a) / (b - a) - r;
                if deficit > MICRON && recess.is_none_or(|(_, largest)| deficit > largest) {
                    recess = Some((d, deficit));
                }
            }
        }
        recess
            .map(|(depth, _)| depth * side)
            .ok_or_else(|| "missing recessed pin shoulder".into())
    };
    // The nearly parallel tip is narrower than a straight line from
    // shoulder to end. A second cut keeps it clear of the goal throat.
    let lower = recess(-1., 0.)?;
    let upper = recess(1., 0.)?;
    let heights = [
        -half,
        recess(-1., -lower)?,
        lower,
        upper,
        recess(1., upper)?,
        half,
    ];
    heights
        .windows(2)
        .map(|height| {
            let [bottom, top] = [height[0], height[1]];
            let mut vertices: Vec<_> = points()
                .filter(|p| (bottom..=top).contains(&p[1]))
                .collect();
            vertices.extend(section(bottom).chain(section(top)));
            pin_support(&vertices, [bottom, top], tilt, support)
        })
        .collect()
}
