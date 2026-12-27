//! Ozton-specific credential location and CAD connector resolution.
use std::{env, path::PathBuf};

pub use onshape_api::{OnshapeClient, OnshapeConfig, OnshapeRef, sign_request};

use crate::OnshapeAssembly;

/// Use an explicit environment pair or the per-user credentials for cad.onshape.com.
pub fn load_config() -> Result<OnshapeConfig, onshape_api::Error> {
    if env::var_os("ONSHAPE_ACCESS_KEY").is_some_and(|value| !value.is_empty())
        || env::var_os("ONSHAPE_SECRET_KEY").is_some_and(|value| !value.is_empty())
    {
        return OnshapeConfig::from_env();
    }

    let config_home = env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|dir| dir.is_absolute())
        .or_else(|| env::home_dir().map(|home| home.join(".config")))
        .ok_or_else(|| {
            onshape_api::Error::Api("cannot locate the user configuration directory".into())
        })?;
    OnshapeConfig::load_from_file(&config_home.join("ozton/onshape.json"))
}

// Assembly responses omit Part Studio feature names. Only look up studios in
// this document when a band has an unmatched end, once per pinned element.
pub(crate) fn resolve_band_connectors(
    client: &OnshapeClient,
    r: &OnshapeRef,
    doc: &mut OnshapeAssembly,
) -> Vec<String> {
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
        return vec![];
    }
    let studios: std::collections::BTreeSet<_> = doc
        .parts
        .iter()
        .filter(|p| {
            p.document_id == r.document_id
                && !p.element_id.is_empty()
                && p.mate_connectors.iter().any(|c| c.name.is_empty())
        })
        .map(|p| p.element_id.clone())
        .collect();
    let mut warnings = Vec::new();
    for element in studios {
        let studio = OnshapeRef {
            element_id: element.clone(),
            ..r.clone()
        };
        #[derive(serde::Deserialize)]
        struct Features {
            features: Vec<crate::AssemblyFeature>,
        }
        match client.get_part_studio_features::<Features>(&studio) {
            Ok(list) => doc.resolve_connector_names(&r.document_id, &element, &list.features),
            Err(e) => warnings.push(format!(
                "Could not resolve Part Studio connectors in {element}: {e}"
            )),
        }
    }
    warnings
}
