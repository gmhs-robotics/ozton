//! Bind part-local meshes to their rigid bodies once per CAD compilation.
use std::collections::{HashMap, HashSet};

use glam::{Mat4, Quat, Vec3};

use super::{CadModelSpec, resolve_node_occurrence};

pub(crate) struct Part<'a> {
    pub path: Vec<String>,
    pub body: &'a str,
    pub world: Mat4,
    pub mesh: gltf::Mesh<'a>,
    pub label: &'a str,
}

pub(crate) fn pose(p: [f64; 3], q: [f64; 4]) -> Mat4 {
    Mat4::from_rotation_translation(
        Quat::from_array(q.map(|x| x as f32)),
        Vec3::from_array(p.map(|x| x as f32)),
    )
}

pub(crate) fn parts<'a>(cad: &'a CadModelSpec, doc: &'a gltf::Gltf) -> Vec<Part<'a>> {
    let Some(scene) = doc.default_scene().or_else(|| doc.scenes().next()) else {
        return vec![];
    };
    let bodies: HashMap<_, _> = cad
        .body_occurrences
        .iter()
        .flat_map(|(id, paths)| paths.iter().map(move |path| (path, id.as_str())))
        .collect();
    let base = pose(cad.translation_m, cad.rotation_xyzw);
    let mut stack: Vec<_> = scene.nodes().map(|n| (n, base, vec![])).collect();
    let mut visited = HashSet::new();
    let mut parts = Vec::new();
    while let Some((node, parent, mut path)) = stack.pop() {
        if !visited.insert(node.index()) {
            return vec![];
        }
        if let Some(ids) = resolve_node_occurrence(&node, !path.is_empty()) {
            path = ids;
        }
        let world = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
        stack.extend(node.children().map(|n| (n, world, path.clone())));
        let Some(mesh) = node.mesh() else { continue };
        let Some(&body) = bodies.get(&path) else {
            continue;
        };
        let label = mesh.name().or(node.name()).unwrap_or_default();
        parts.push(Part {
            path,
            body,
            world,
            mesh,
            label,
        });
    }
    parts
}
