//! Treat a rigid catalog wheel assembled from a hub and rollers as one tread.
//! The leaf poses, meshes and individual mass contributions remain unchanged.
use ozton_robot_model::components::wheel::omni::Rollers;

use super::*;

pub(super) struct Assembly {
    pub path: Vec<String>,
    pub rollers: Option<Rollers>,
}

pub(super) fn identify(
    scene: &mut Scene<'_>,
    meshes: &[TriangleMesh],
    masses: &[Mass],
    groups: &[Vec<usize>],
    up: Matrix,
) -> (Vec<bool>, std::collections::HashMap<usize, Assembly>) {
    let mut assemblies = std::collections::HashMap::new();
    let mut skip = vec![false; scene.parts.len()];
    let mut body = vec![0; scene.parts.len()];
    for (id, group) in groups.iter().enumerate() {
        for &i in group {
            body[i] = id;
        }
    }
    for (path, range, pose, size) in &scene.wheel_assemblies {
        let first = range.start;
        if range.is_empty()
            || range.clone().any(|i| {
                body[i] != body[first]
                    || skip[i]
                    || matches!(scene.parts[i].component, Component::Wheel(..))
            })
        {
            continue;
        }
        let pose = mul(up, *pose);
        let Some(bounds) = Bounds::from_points(
            range
                .clone()
                .filter_map(|i| {
                    let part = &scene.parts[i];
                    let local = mul(inverse(pose), part.pose);
                    Some(
                        meshes[part.mesh?]
                            .vertices
                            .iter()
                            .map(move |&v| point(local, v)),
                    )
                })
                .flatten(),
        ) else {
            continue;
        };
        let dimensions = bounds.size();
        let mut sorted = dimensions;
        sorted.sort_by(f64::total_cmp);
        // Reject containers named for a wheel but including a larger mechanism.
        if sorted[1..]
            .iter()
            .any(|d| (d - 2. * size.radius_m).abs() > size.radius_m * 0.1)
        {
            continue;
        }
        let rollers = if size.kind == WheelSurfaceKind::Omni {
            let axis = unit(rot(
                pose,
                Component::Wheel(size.kind, size.radius_m).axis(dimensions),
            ));
            let center = point(pose, bounds.center());
            rim_rollers(
                center,
                axis,
                size.radius_m,
                range.clone().filter_map(|index| {
                    let part = &scene.parts[index];
                    let mesh = meshes.get(part.mesh?)?;
                    Some((
                        part.position(),
                        masses.get(index)?.transform(part.pose),
                        mesh.vertices
                            .iter()
                            .map(move |vertex| point(part.pose, *vertex)),
                    ))
                }),
            )
        } else {
            None
        };
        let representative = &mut scene.parts[first];
        let local = mul(inverse(representative.pose), pose);
        representative.component = Component::Wheel(size.kind, size.radius_m);
        representative.wheel_size = Some(*size);
        representative.size = dimensions;
        representative.center = point(local, bounds.center());
        representative.axis = rot(local, representative.component.axis(dimensions));
        representative.path_label = representative
            .path_label
            .rsplit_once(" / ")
            .map(|(parent, _)| parent.to_string())
            .unwrap_or_else(|| representative.path_label.clone());
        assemblies.insert(
            first,
            Assembly {
                path: path.clone(),
                rollers,
            },
        );
        skip[first + 1..range.end].fill(true);
    }
    (skip, assemblies)
}

// A rigid wheel assembly may still contain the individual roller meshes.
// Project the part inertia onto the bearing tangent and measure the radius
// across the tread. Hub halves cross the axle, pins do not reach the rim.
fn rim_rollers(
    center: V,
    axis: V,
    radius: f64,
    parts: impl Iterator<Item = (V, Mass, impl Iterator<Item = V>)>,
) -> Option<Rollers> {
    let mut count = 0_usize;
    let mut total_radius = 0.;
    let mut total_inertia = 0.;
    for (position, mass, vertices) in parts {
        let offset = sub(position, center);
        let radial = sub(offset, scale(axis, dot(offset, axis)));
        let distance = norm(radial);
        if distance <= 0. || distance >= radius {
            continue;
        }
        let direction = unit(radial);
        let extent = vertices
            .map(|vertex| dot(sub(vertex, position), direction))
            .fold(0.0_f64, f64::max);
        // Use the same nominal diameter tolerance as assembly recognition.
        if extent <= 0. || extent >= distance || (distance + extent - radius).abs() > 0.1 * radius {
            continue;
        }
        let tangent = glam::DVec3::from(cross(axis, direction));
        let inertia = tangent.dot(glam::DMat3::from_cols_array(&mass.tensor) * tangent);
        if !inertia.is_finite() || inertia <= 0. {
            continue;
        }
        count += 1;
        total_radius += extent;
        total_inertia += inertia;
    }
    if count < 2 {
        return None;
    }
    Some(Rollers {
        count,
        radius_m: total_radius / count as f64,
        inertia_kg_m2: total_inertia / count as f64,
    })
}

#[test]
fn roller_dimensions_and_inertia_follow_the_rim_meshes() {
    let mass = Mass {
        kg: 0.003,
        com: [0.; 3],
        tensor: [1e-7, 0., 0., 0., 2e-7, 0., 0., 0., 3e-7],
    };
    let parts = [0., 0.01, 0.04, -0.04].into_iter().map(|distance| {
        let position = scale(X, distance);
        (
            position,
            mass,
            [distance - 0.01, distance + 0.01]
                .into_iter()
                .map(|x| scale(X, x)),
        )
    });
    let result = rim_rollers([0.; 3], Z, 0.05, parts).unwrap();
    assert_eq!(result.count, 2);
    assert!((result.radius_m - 0.01).abs() < 1e-10);
    assert_eq!(result.inertia_kg_m2, 2e-7);
}
