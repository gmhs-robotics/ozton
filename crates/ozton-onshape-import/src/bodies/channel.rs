//! Preserve the open side of a formed channel. Pair the outer and inner
//! sheet faces by projected triangle area, ignoring perforations and bends.
use super::*;

pub(super) fn walls(mesh: &TriangleMesh) -> Option<Vec<(Matrix, V)>> {
    let (frame, half) = mesh.obb()?;
    let inv = inverse(frame);
    let vertices: Vec<_> = mesh.vertices.iter().map(|&p| point(inv, p)).collect();
    let length = (0..3).max_by(|&i, &j| half[i].total_cmp(&half[j]))?;
    let mut planes: [BTreeMap<i64, f64>; 3] = Default::default();
    // Group coplanar facets at the precision of the GLB export.
    const MICRON: f64 = 1e-6;
    for tri in &mesh.triangles {
        let [a, b, c] = tri.map(|i| vertices[i as usize]);
        let n = cross(sub(b, a), sub(c, a));
        for axis in 0..3 {
            if axis != length
                && (a[axis] - b[axis]).abs() < MICRON
                && (a[axis] - c[axis]).abs() < MICRON
            {
                *planes[axis]
                    .entry((a[axis] / MICRON).round() as i64)
                    .or_default() += n[axis].abs();
            }
        }
    }
    let mut sections = Vec::new();
    for (axis, faces) in planes.iter().enumerate() {
        for sign in [-1., 1.] {
            let mut ranked: Vec<_> = faces
                .iter()
                .filter(|(k, _)| **k as f64 * sign > 0.)
                .collect();
            ranked.sort_by(|a, b| b.1.total_cmp(a.1));
            let [a, b, ..] = ranked.as_slice() else {
                continue;
            };
            let inner = (*a.0).abs().min((*b.0).abs()) as f64 * MICRON;
            let outer = (*a.0).abs().max((*b.0).abs()) as f64 * MICRON;
            if (outer - half[axis]).abs() <= MICRON && outer > inner {
                sections.push((axis, sign, outer - inner, b.1));
            }
        }
    }
    sections.sort_by(|a, b| b.3.total_cmp(a.3));
    let [a, b, c, ..] = sections.as_slice() else {
        return None;
    };
    let web = a.0 ^ b.0 ^ c.0;
    let &(_, side, gauge, _) = sections[..3].iter().find(|s| s.0 == web)?;
    let mut walls = Vec::new();
    for &(axis, sign, thickness, _) in &sections[..3] {
        let mut center = [0.; 3];
        let mut size = half;
        size[axis] = thickness / 2.;
        center[axis] = sign * (half[axis] - size[axis]);
        if axis != web {
            size[web] -= gauge / 2.;
            center[web] = -side * gauge / 2.;
        }
        walls.push((mul(frame, translate(center)), size));
    }
    Some(walls)
}
