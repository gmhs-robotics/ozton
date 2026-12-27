//! Part-owned assembly mate connectors are attachment points on the imported rigid bodies.

use ozton_sim_core::CadConnector;

use crate::{
    bodies::BuiltBodies,
    math::{inverse, point},
    traversal::Scene,
};

pub(crate) fn extract(scene: &Scene<'_>, built: &BuiltBodies) -> Vec<CadConnector> {
    scene
        .features
        .iter()
        .filter(|feature| {
            feature
                .data
                .feature_type
                .eq_ignore_ascii_case("mateConnector")
        })
        .filter_map(|feature| {
            let data = &feature.data.feature_data;
            let cs = data.mate_connector_cs.as_ref()?;
            let path = [feature.scope.as_slice(), data.occurrence.as_slice()].concat();
            let part = &scene.parts[scene.paths.get(&path)?.clone().next()?];
            if part.path != path || feature.data.id.is_empty() {
                return None;
            }
            let name = if data.name.trim().is_empty() {
                feature.data.name.trim()
            } else {
                data.name.trim()
            };
            if name.is_empty() {
                return None;
            }
            let position_body_m = point(
                inverse(built.body_frames[part.body]),
                point(part.pose, cs.origin),
            );
            position_body_m
                .iter()
                .all(|value| value.is_finite())
                .then(|| CadConnector {
                    id: feature.scoped_id(),
                    name: name.to_owned(),
                    owner: part.path_label.clone(),
                    body_id: built.bodies[part.body].id.clone(),
                    position_body_m,
                })
        })
        .chain(scene.part_connectors.iter().filter_map(|&(i, connector)| {
            let part = &scene.parts[i];
            let position_body_m = point(
                inverse(built.body_frames[part.body]),
                point(part.pose, connector.cs.as_ref()?.origin),
            );
            position_body_m
                .iter()
                .all(|v| v.is_finite())
                .then(|| CadConnector {
                    id: format!("{}/{}", part.path.join("/"), connector.feature_id),
                    name: connector.name.trim().to_owned(),
                    owner: part.path_label.clone(),
                    body_id: built.bodies[part.body].id.clone(),
                    position_body_m,
                })
        }))
        .collect()
}

/// Part Studios to consult when an Ozton band has an unmatched connector.
pub fn band_connector_studios(
    doc: &crate::OnshapeAssembly,
    document: &str,
) -> std::collections::BTreeSet<String> {
    let mut counts = std::collections::HashMap::new();
    for assembly in std::iter::once(&doc.root_assembly).chain(&doc.sub_assemblies) {
        for f in assembly
            .features
            .iter()
            .filter(|f| !f.suppressed && f.feature_type.eq_ignore_ascii_case("mateConnector"))
        {
            let name = if f.feature_data.name.trim().is_empty() {
                &f.name
            } else {
                &f.feature_data.name
            };
            if let Some(tag) = ozton_sim_core::OztonConnectorTag::parse(name)
                && tag.kind == ozton_sim_core::OztonConnectorKind::Band
            {
                *counts.entry(tag.normalized_id).or_insert(0) += 1;
            }
        }
    }
    if !counts.values().any(|&n| n == 1) {
        return std::collections::BTreeSet::new();
    }
    doc.parts
        .iter()
        .filter(|p| {
            p.document_id == document
                && !p.element_id.is_empty()
                && p.mate_connectors.iter().any(|c| c.name.is_empty())
        })
        .map(|p| p.element_id.clone())
        .collect()
}
