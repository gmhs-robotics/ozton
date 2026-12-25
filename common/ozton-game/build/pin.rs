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
pub(super) fn pin_support(
    points: &[Point],
    half: f64,
    tilt: f64,
    support_height: f64,
) -> Result<Vec<Point>, Error> {
    // Keep the full flat ends so an upright pin rests on a face.
    let (sin, cos) = tilt.sin_cos();
    let mut hull: Vec<_> = points
        .iter()
        .copied()
        .filter(|p| {
            (p[1].abs() - half).abs() < MICRON
                || (p[2] * sin - p[1] * cos - support_height).abs() < MICRON
        })
        .map(|[x, y, z]| [x, -z, y])
        .collect();
    let mut support = |[dx, dy, dz]: Point| -> Result<(), Error> {
        let dot = |[x, y, z]: Point| x * dx + y * dy + z * dz;
        let [x, y, z] = points
            .iter()
            .copied()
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
        support([x, 0., z])?;
        for sign in [-1., 1.] {
            support([x, sign, z])?;
        }
    }
    Ok(hull)
}
