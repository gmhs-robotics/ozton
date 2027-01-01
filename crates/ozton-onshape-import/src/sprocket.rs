//! Measure opposed groove seats on a regular sprocket from its original CAD triangles.

/// Only unambiguous A/B pairs on the same occurrence can define a reference.
pub fn named_pairs(connectors: &[CadConnector]) -> Vec<(String, SprocketGrooves)> {
    let mut groups = BTreeMap::<_, Vec<_>>::new();
    for connector in connectors {
        let name = connector.name.trim().to_ascii_uppercase();
        let Some(((id, teeth), end)) = name
            .strip_prefix("OZTON_SPROCKET_")
            .and_then(|name| name.rsplit_once('_'))
            .and_then(|(name, end)| Some((name.rsplit_once('_')?, end)))
            .and_then(|((id, teeth), end)| Some(((id, teeth.parse::<u16>().ok()?), end)))
        else {
            continue;
        };
        if !id.is_empty() && matches!(end, "A" | "B") {
            groups
                .entry((connector.owner.as_str(), id.to_owned(), teeth))
                .or_default()
                .push((end == "B", &connector.id));
        }
    }
    groups
        .into_iter()
        .filter_map(|((owner, id, teeth), mut grooves)| {
            grooves.sort_unstable();
            let [(false, a), (true, b)] = grooves.as_slice() else {
                return None;
            };
            Some((
                format!("{id} · {teeth} teeth · {owner}"),
                SprocketGrooves {
                    grooves: [(*a).clone(), (*b).clone()],
                    teeth,
                },
            ))
        })
        .collect()
}

use std::{collections::BTreeMap, f64::consts::TAU};

use ozton_robot_model::{
    CadConnector,
    components::mechanical::rubber_band::net::{CAD_TOLERANCE_M as TOLERANCE, SprocketGrooves},
};

use crate::{Bounds, math::*};

/// Generated seats are internal to a routed loop, never general-purpose mounts.
pub fn is_measured(connector: &CadConnector) -> bool {
    connector.id.starts_with("sprocket:") && connector.owner.starts_with("sprocket:")
}

pub struct Sprocket {
    pub teeth: u16,
    pub center: V,
    pub axis: V,
    radial: V,
    half_width: f64,
}

impl Sprocket {
    /// Work in the part frame. The narrow dimension must be the axle and
    /// the rim must repeat at a uniform pitch. Reject ambiguous or smooth rims.
    pub fn measure(
        triangles: impl Iterator<Item = [V; 3]> + Clone,
        to_body: Matrix,
    ) -> Option<Self> {
        let bounds = Bounds::from_points(triangles.clone().flatten())?;
        let size = bounds.size();
        let axial = (0..3).min_by(|&a, &b| size[a].total_cmp(&size[b]))?;
        let axis = [X, Y, Z][axial];
        let x = [Y, Z, X][axial];
        let y = cross(axis, x);
        let center = bounds.center();
        let local = triangles.map(|tri| tri.map(|p| sub(p, center)));
        let radius = |p| dot(p, x).hypot(dot(p, y));
        let outer = local.clone().flatten().map(radius).reduce(f64::max)?;
        let angles = local
            .clone()
            .flatten()
            .filter(|&p| radius(p) >= outer - TOLERANCE)
            .map(|p| dot(p, y).atan2(dot(p, x)));
        let (teeth, phase) = tooth_pattern(angles, outer)?;
        let radial = add(scale(x, phase.cos()), scale(y, phase.sin()));
        let normal = cross(axis, radial);
        // Intersect the mesh edges with the plane bisecting two adjacent tips.
        // The outermost points on each side are the floors of opposite grooves.
        let mut roots = [0.0_f64; 2];

        for tri in local.clone() {
            for i in 0..3 {
                let (a, b) = (tri[i], tri[(i + 1) % 3]);
                let (u, v) = (dot(a, normal), dot(b, normal));
                if u == v || u * v > 0. {
                    continue;
                }
                let p = add(a, scale(sub(b, a), u / (u - v)));
                let r = dot(p, radial);
                let root = &mut roots[usize::from(r < 0.)];
                *root = root.max(r.abs());
            }
        }
        let root = (roots[0] + roots[1]) * 0.5;
        // A faceted cylinder also has periodic vertices. A groove must be
        // concave, inside the chord connecting adjacent tooth tips.
        let chord = outer * (TAU / (2. * f64::from(teeth))).cos();
        if root <= TOLERANCE || chord - root <= TOLERANCE || (roots[0] - roots[1]).abs() > TOLERANCE
        {
            return None;
        }
        // Exclude the projecting central boss when locating the rim faces.
        let mut width = 0.0_f64;
        for p in local.flatten() {
            if radius(p) >= root - TOLERANCE {
                width = width.max(dot(p, axis).abs());
            }
        }
        (width > 0.).then(|| Self {
            teeth,
            center: point(to_body, center),
            axis: rot(to_body, axis),
            radial: rot(to_body, scale(radial, root)),
            half_width: width,
        })
    }

    /// The side is in the part's local frame, independent of the current rotor pose.
    pub fn guides(&self, path: &[String], body: &str, positive: bool) -> [CadConnector; 2] {
        let owner = format!("sprocket:{}", serde_json::Value::from(path));
        let side = if positive { 1. } else { -1. };
        let center = add(self.center, scale(self.axis, side * self.half_width));
        ["A", "B"].map(|end| CadConnector {
            id: format!("{owner}:{}:{side}:{end}", self.teeth),
            name: format!("Measured groove {}T {end}", self.teeth),
            owner: owner.clone(),
            body_id: body.to_owned(),
            position_body_m: add(
                center,
                scale(self.radial, if end == "A" { 1. } else { -1. }),
            ),
        })
    }
}

fn tooth_pattern(angles: impl Iterator<Item = f64>, radius: f64) -> Option<(u16, f64)> {
    let mut tips: Vec<_> = angles.collect();
    tips.sort_unstable_by(f64::total_cmp);
    let gap = |i: usize| (tips[(i + 1) % tips.len()] - tips[i]).rem_euclid(TAU);
    let start = (0..tips.len()).max_by(|&i, &j| gap(i).total_cmp(&gap(j)))?;
    let split = gap(start) * 0.5;
    let mut centers = vec![];
    let mut first = tips[(start + 1) % tips.len()];
    for n in 1..=tips.len() {
        let i = (start + n) % tips.len();
        if gap(i) > split {
            centers.push(first + (tips[i] - first).rem_euclid(TAU) * 0.5);
            first = tips[(i + 1) % tips.len()];
        }
    }
    let count = u16::try_from(centers.len()).ok()?;
    if count < 4 || !count.is_multiple_of(2) {
        return None;
    }
    let pitch = TAU / f64::from(count);
    for (i, theta) in centers.iter().enumerate() {
        let error = theta - centers[0] - pitch * i as f64;
        if error.sin().abs() * radius > TOLERANCE || error.cos() < 0. {
            return None;
        }
    }
    // Anchor the pattern in the part frame so changes in tessellation or
    // triangle order cannot pick a different starting tooth on reimport.
    let phase = centers[0] + pitch * 0.5;
    Some((count, phase - (phase / pitch).round() * pitch))
}

/// Recompute saved seats from the new mesh. A changed path or pitch leaves
/// the route unresolved so the normal import validation reports it.
pub(crate) fn restore(
    out: &mut Vec<CadConnector>,
    old: &ozton_robot_model::RobotCadBundle,
    scene: &crate::traversal::Scene<'_>,
    built: &crate::bodies::BuiltBodies,
    meshes: &[crate::TriangleMesh],
) {
    let owners: std::collections::HashSet<_> = old
        .constraints
        .connectors
        .iter()
        .filter_map(|c| c.owner.strip_prefix("sprocket:"))
        .filter_map(|json| serde_json::from_str::<Vec<String>>(json).ok())
        .collect();
    if owners.is_empty() {
        return;
    }
    for part in scene.parts.iter().filter(|p| {
        owners.contains(&p.path)
            && crate::vex_catalog::passive_kind(&p.raw_name) == Some("Sprocket")
    }) {
        let Some(mesh) = part.mesh.map(|i| &meshes[i]) else {
            continue;
        };
        let frame = mul(
            inverse(built.body_frames[part.body]),
            mul(built.cad_to_z_up, mesh.transform),
        );
        let triangles = mesh
            .triangles
            .iter()
            .map(|tri| tri.map(|i| mesh.vertices[i as usize]));
        let Some(profile) = Sprocket::measure(triangles, frame) else {
            continue;
        };
        for side in [true, false] {
            let pair = profile.guides(&part.path, &built.bodies[part.body].id, side);
            if old
                .constraints
                .connectors
                .iter()
                .any(|c| c.id == pair[0].id)
            {
                out.extend(pair);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rim(count: usize, depth: f64) -> Vec<[V; 3]> {
        let at = |i: usize, z: f64| {
            let angle = TAU * i as f64 / count as f64;
            let radius = if i.is_multiple_of(2) {
                0.025
            } else {
                0.025 - depth
            };
            [radius * angle.cos(), radius * angle.sin(), z]
        };
        (0..count)
            .flat_map(|i| {
                let [a, b, c, d] = [
                    at(i, -0.003),
                    at(i + 1, -0.003),
                    at(i + 1, 0.003),
                    at(i, 0.003),
                ];
                [[a, b, c], [c, d, a]]
            })
            .collect()
    }

    #[test]
    fn groove_measurement_rejects_convex_facets_and_odd_teeth() {
        assert!(Sprocket::measure(rim(24, 0.).into_iter(), ID).is_none());
        assert!(Sprocket::measure(rim(22, 0.004).into_iter(), ID).is_none());
        let mesh = rim(24, 0.004);
        let a = Sprocket::measure(mesh.iter().copied(), ID).unwrap();
        let b = Sprocket::measure(mesh.iter().rev().copied(), ID).unwrap();
        assert_eq!(a.teeth, 12);
        assert!((norm(a.radial) - 0.021).abs() < 1e-9);
        assert!((a.half_width - 0.003).abs() < 1e-9);
        assert_eq!(
            a.guides(&["a/b".into()], "body", true),
            b.guides(&["a/b".into()], "body", true)
        );
    }
}
