//! Decode Onshape binary glTF (GLB) exports while preserving full assembly occurrence paths.
//!
//! Onshape attaches `PTC_onshape_metadata.id = [occ_0, occ_1, ...]` to assembly occurrence
//! container nodes (`node.mesh().is_none()`), and attaches the Part Studio body ID (e.g. `["JFD"]`)
//! to leaf geometry nodes (`node.mesh().is_some()`). Leaf part IDs must never clobber their
//! parent occurrence path.

use std::collections::{HashMap, HashSet};

use gltf::buffer::Source;

use super::{TriangleMesh, invalid};
use crate::{ImportError, math::*};

/// Raw `PTC_onshape_metadata.id` array attached to a glTF node.
pub fn onshape_occurrence(node: &gltf::Node<'_>) -> Option<Vec<String>> {
    let path: Vec<_> = node
        .extension_value("PTC_onshape_metadata")?
        .get("id")?
        .as_array()?
        .iter()
        .map(|id| id.as_str().map(str::to_owned))
        .collect::<Option<_>>()?;
    (!path.is_empty()).then_some(path)
}

/// Canonical Onshape occurrence path update rule shared by `ozton-sim-onshape` and `ozton-hub`:
/// returns `Some(path)` only when `node` defines a new assembly occurrence path rather than a
/// Part Studio leaf body ID (`["JFD"]`) beneath an already-resolved occurrence container.
pub fn resolve_node_occurrence(node: &gltf::Node<'_>, has_parent_occ: bool) -> Option<Vec<String>> {
    let ids = onshape_occurrence(node)?;
    if node.mesh().is_some() && has_parent_occ {
        return None;
    }
    Some(ids)
}

pub(crate) fn decode_gltf(bytes: &[u8]) -> Result<Vec<TriangleMesh>, ImportError> {
    let mut doc = gltf::Gltf::from_slice(bytes).map_err(|e| invalid(&e.to_string()))?;
    let mut buffers = Vec::new();
    for buffer in doc.document.buffers() {
        let data = match buffer.source() {
            Source::Bin => doc
                .blob
                .take()
                .ok_or_else(|| invalid("missing GLB binary chunk"))?,
            Source::Uri(_) => {
                return Err(invalid("expected a self-contained binary Onshape GLB"));
            }
        };
        if data.len() < buffer.length() {
            return Err(invalid("truncated GLB buffer"));
        }
        buffers.push(data);
    }
    for view in doc.views() {
        let len = buffers[view.buffer().index()].len();
        if view.offset() > len || view.length() > len - view.offset() {
            return Err(invalid("invalid GLB buffer view"));
        }
    }

    let mut meshes = Vec::new();
    let mut stack = Vec::new();
    if let Some(scene) = doc.default_scene().or_else(|| doc.scenes().next()) {
        stack.extend(scene.nodes().map(|node| (node, ID, None)));
    } else {
        let children: HashSet<_> = doc
            .nodes()
            .flat_map(|n| n.children().map(|c| c.index()))
            .collect();
        stack.extend(
            doc.nodes()
                .filter(|n| !children.contains(&n.index()))
                .map(|node| (node, ID, None)),
        );
    }

    let mut seen = HashSet::new();
    let collars = crate::vex_catalog::collar_meshes(&doc);
    let mut occurrences = HashMap::new();
    while let Some((node, parent, inherited)) = stack.pop() {
        if !seen.insert(node.index()) {
            return Err(invalid("cyclic or shared glTF node"));
        }
        let m = node.transform().matrix();
        let matrix = std::array::from_fn(|i| m[i % 4][i / 4] as f64);
        let transform = mul(parent, matrix);
        let mut frame: Option<(usize, Matrix)> =
            inherited.map(|(index, local)| (index, mul(local, matrix)));
        let name = || {
            node.name()
                .map(str::to_owned)
                .unwrap_or_else(|| format!("node_{}", node.index()))
        };
        if let Some(path) = resolve_node_occurrence(&node, inherited.is_some()) {
            let index = *occurrences.entry(path.clone()).or_insert_with(|| {
                let index = meshes.len();
                meshes.push(empty_mesh(name(), path, transform));
                index
            });
            if frame.is_none_or(|(parent_idx, _)| parent_idx != index) {
                frame = Some((index, ID));
            }
        }
        stack.extend(node.children().map(|child| (child, transform, frame)));
        let Some(mesh) = node.mesh() else {
            continue;
        };
        if let Some((index, local)) = frame {
            if collars.contains(&mesh.index())
                && crate::vex_catalog::is_collar_feature(&meshes[index].name)
            {
                meshes[index].name = "Shaft collar".into();
            }
            append_triangles(&mut meshes[index], mesh, local, &buffers)?;
        } else {
            let name = node.name().or(mesh.name()).map_or_else(name, str::to_owned);
            let mut geometry = empty_mesh(name, Vec::new(), transform);
            append_triangles(&mut geometry, mesh, ID, &buffers)?;
            meshes.push(geometry);
        }
    }
    meshes.retain(|mesh| !mesh.triangles.is_empty());
    if meshes.is_empty() {
        return Err(invalid("GLB contains no triangle geometry"));
    }
    Ok(meshes)
}

fn empty_mesh(name: String, occurrence: Vec<String>, transform: Matrix) -> TriangleMesh {
    TriangleMesh {
        name,
        occurrence,
        vertices: Vec::new(),
        triangles: Vec::new(),
        transform,
    }
}

fn append_triangles(
    geometry: &mut TriangleMesh,
    mesh: gltf::Mesh<'_>,
    transform: Matrix,
    buffers: &[Vec<u8>],
) -> Result<(), ImportError> {
    for prim in mesh.primitives() {
        use gltf::mesh::Mode;
        if !matches!(
            prim.mode(),
            Mode::Triangles | Mode::TriangleStrip | Mode::TriangleFan
        ) {
            continue;
        }
        let reader = prim.reader(|b| Some(&buffers[b.index()]));
        let base = geometry.vertices.len() as u32;
        let positions = reader
            .read_positions()
            .ok_or_else(|| invalid("missing vertex positions"))?;
        let count = positions.len() as u32;
        let indices: Vec<_> = reader
            .read_indices()
            .map(|r| r.into_u32().collect())
            .unwrap_or_else(|| (0..count).collect());
        if indices.iter().any(|i| *i >= count) {
            return Err(invalid("vertex index out of bounds"));
        }
        for position in positions {
            let vertex = point(transform, position.map(f64::from));
            if !vertex.into_iter().all(f64::is_finite) {
                return Err(invalid("nonfinite vertex position"));
            }
            geometry.vertices.push(vertex);
        }
        let step = if prim.mode() == Mode::Triangles { 3 } else { 1 };
        for i in (2..indices.len()).step_by(step) {
            let a = if prim.mode() == Mode::TriangleFan {
                0
            } else {
                i - 2
            };
            let mut tri = [indices[a], indices[i - 1], indices[i]].map(|j| j + base);
            if prim.mode() == Mode::TriangleStrip && i % 2 == 1 {
                tri.swap(0, 1);
            }
            geometry.triangles.push(tri);
        }
    }
    Ok(())
}
