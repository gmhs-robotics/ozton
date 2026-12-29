//! Live Onshape import shared by the Hub and MCP.
use std::{
    env,
    path::{Path, PathBuf},
};

use onshape_api::models::OnshapeAssembly;
pub use onshape_api::{OnshapeClient, OnshapeConfig, OnshapeRef};
use ozton_onshape_import::{ImportError, PreparedImport};
use ozton_robot_model::OnshapeSource;
use serde_json::{json, Value};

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

/// Import an Onshape assembly exclusively from an Onshape URL (credentials loaded from
/// `ONSHAPE_ACCESS_KEY`/`ONSHAPE_SECRET_KEY` or `~/.config/ozton/onshape.json`) into the
/// project's canonical `cad/robot.ozcad/` bundle.
pub fn import_onshape(url: &str, project_root: &Path) -> Result<Value, crate::WorkspaceError> {
    let reference = OnshapeRef::parse_url(url).map_err(ozton_onshape_import::ImportError::from)?;
    let config = load_config().map_err(ozton_onshape_import::ImportError::from)?;
    let prepared = prepare_import(&config, &reference, project_root)?;
    let res = prepared.save()?;
    Ok(json!({
        "url": url,
        "bundle_dir": res.bundle.bundle_dir,
        "manifest": res.bundle.manifest,
        "report": res.report,
    }))
}

/// Fetch and validate a live Onshape assembly URL, preparing an atomic install into
/// `<project_root>/cad/robot.ozcad/`. Existing authored configuration is preserved for matching IDs.
pub fn prepare_import(
    config: &OnshapeConfig,
    reference: &OnshapeRef,
    project_root: &Path,
) -> Result<PreparedImport, ImportError> {
    let client = OnshapeClient::new(config);
    let mut doc: OnshapeAssembly = client.assembly(reference)?;
    let microversion = doc.root_assembly.document_microversion.clone();
    let revision = reference.pin_workspace(&microversion)?;
    doc.root_assembly
        .document_id
        .clone_from(&reference.document_id);
    doc.root_assembly
        .element_id
        .clone_from(&reference.element_id);

    if let Ok(Some(elem_name)) = client.get_element_name(&revision) {
        doc.name = elem_name;
    }
    let mass_warning = match client.assembly_mass_properties(&revision) {
        Ok(properties) => {
            doc.mass_properties = properties;
            None
        }
        Err(error) => Some(format!(
            "Onshape assembly mass properties unavailable ({error}); using geometry estimates"
        )),
    };
    let connector_warnings = resolve_band_connectors(&client, &revision, &mut doc);
    let glb = client.export_glb(&revision)?;
    let source = OnshapeSource {
        url: reference.canonical_url(&config.base_url),
        document_id: revision.document_id,
        wvm_type: revision.wvm_type.as_str().into(),
        wvm_id: revision.wvm_id,
        microversion: if microversion.is_empty() {
            reference.wvm_id.clone()
        } else {
            microversion
        },
        element_id: revision.element_id,
    };
    let mut prepared = PreparedImport::from_onshape_snapshot(&doc, glb, source, project_root)?;
    prepared.extend_warnings(mass_warning.into_iter().chain(connector_warnings));
    Ok(prepared)
}

// Assembly responses omit Part Studio feature names. Only look up studios in
// this document when a band has an unmatched end, once per pinned element.
fn resolve_band_connectors(
    client: &OnshapeClient,
    r: &OnshapeRef,
    doc: &mut OnshapeAssembly,
) -> Vec<String> {
    let studios = ozton_onshape_import::band_connector_studios(doc, &r.document_id);
    let mut warnings = Vec::new();
    for element in studios {
        let studio = OnshapeRef {
            element_id: element.clone(),
            ..r.clone()
        };
        match client.part_studio_features(&studio) {
            Ok(list) => doc.resolve_connector_names(&r.document_id, &element, &list.features),
            Err(e) => warnings.push(format!(
                "Could not resolve Part Studio connectors in {element}: {e}"
            )),
        }
    }
    warnings
}
