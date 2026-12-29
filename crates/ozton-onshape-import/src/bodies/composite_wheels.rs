//! Treat a rigid catalog wheel assembled from a hub and rollers as one tread.
//! The leaf poses, meshes and individual mass contributions remain unchanged.
use super::*;

pub(super) fn identify(
    scene: &mut Scene<'_>,
    meshes: &[TriangleMesh],
    groups: &[Vec<usize>],
    up: Matrix,
) -> (Vec<bool>, std::collections::HashMap<usize, Vec<String>>) {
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
        assemblies.insert(first, path.clone());
        skip[first + 1..range.end].fill(true);
    }
    (skip, assemblies)
}
