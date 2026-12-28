//! A feature name is only useful in its assembly. The mesh index identifies
//! other instances of the same part, even in unrelated subassemblies.
use std::collections::HashSet;

pub fn is_collar_feature(name: &str) -> bool {
    name.split_whitespace()
        .next()
        .is_some_and(|s| s.eq_ignore_ascii_case("Cut-Extrude2"))
}

pub fn collar_meshes(doc: &gltf::Gltf) -> HashSet<usize> {
    let mut meshes = HashSet::new();
    for parent in doc.nodes().filter(|n| n.mesh().is_none()) {
        let Some(name) = parent.name() else { continue };
        for part in parent
            .children()
            .filter(|n| n.name().is_some_and(is_collar_feature))
        {
            if super::passive_kind(&format!("{name} / Cut-Extrude2")) == Some("Shaft collar") {
                for node in std::iter::once(part.clone()).chain(part.children()) {
                    if let Some(mesh) = node.mesh() {
                        meshes.insert(mesh.index());
                    }
                }
            }
        }
    }
    meshes
}
