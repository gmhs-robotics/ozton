//! Part Studio features can be anonymous even when the assembly identifies the part.
use std::collections::HashSet;

use ozton_sim_onshape::{clean_display_name, vex_catalog::is_catalog_wheel};

/// Use only mesh references from this GLB. Other Part Studios also use Cut-Extrude2.
pub(super) fn collar_meshes(doc: &gltf::Gltf) -> HashSet<usize> {
    doc.nodes()
        .filter(|node| {
            node.name().is_some_and(|name| {
                clean_display_name(name)
                    .to_ascii_lowercase()
                    .contains("standoff with shaft collars")
            })
        })
        .flat_map(|assembly| assembly.children())
        .filter(|part| part.name().is_some_and(is_collar_feature))
        .flat_map(|part| part.children())
        .filter_map(|leaf| leaf.mesh().map(|mesh| mesh.index()))
        .collect()
}

fn is_collar_feature(label: &str) -> bool {
    label
        .split(" <")
        .next()
        .is_some_and(|name| name.eq_ignore_ascii_case("Cut-Extrude2"))
}

pub(super) fn label(raw: &str, parents: &[String], collar: bool) -> String {
    if collar && is_collar_feature(raw) {
        return "Shaft collar".into();
    }
    // Only use assembly identity for opaque subparts, never named accessories.
    if (raw == "NONE"
        || raw.starts_with("CirPattern")
        || raw.starts_with("Boss-Extrude")
        || raw.contains("-solid"))
        && let Some(wheel) = parents.iter().rev().find(|name| is_catalog_wheel(name))
    {
        return clean_display_name(wheel);
    }
    clean_display_name(raw)
}
