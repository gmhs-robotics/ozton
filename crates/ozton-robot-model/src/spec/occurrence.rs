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

/// Canonical Onshape occurrence path update rule shared by `ozton-onshape-import` and `ozton-hub`:
/// returns `Some(path)` only when `node` defines a new assembly occurrence path rather than a
/// Part Studio leaf body ID (`["JFD"]`) beneath an already-resolved occurrence container.
pub fn resolve_node_occurrence(node: &gltf::Node<'_>, has_parent_occ: bool) -> Option<Vec<String>> {
    let ids = onshape_occurrence(node)?;
    if node.mesh().is_some() && has_parent_occ {
        return None;
    }
    Some(ids)
}
