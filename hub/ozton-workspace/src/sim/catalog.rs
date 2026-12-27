use std::path::Path;

use ozton_sim_core::FieldRegistry;
use serde_json::{json, Value};

/// Import an Onshape assembly exclusively from an Onshape URL (credentials loaded from
/// `ONSHAPE_ACCESS_KEY`/`ONSHAPE_SECRET_KEY` or `~/.config/ozton/onshape.json`) into the
/// project's canonical `cad/robot.ozcad/` bundle (`sim-import-onshape`).
pub fn import_onshape(url: &str, project_root: &Path) -> Result<Value, crate::WorkspaceError> {
    use crate::onshape::{self, OnshapeRef};

    let reference = OnshapeRef::parse_url(url).map_err(ozton_sim_onshape::ImportError::from)?;
    let config = onshape::load_config().map_err(ozton_sim_onshape::ImportError::from)?;
    let prepared = onshape::prepare_import(&config, &reference, project_root)?;
    let res = prepared.save()?;
    Ok(json!({
        "url": url,
        "bundle_dir": res.bundle.bundle_dir,
        "manifest": res.bundle.manifest,
        "report": res.report,
    }))
}

/// List competition layouts for Hub projects.
pub fn fields() -> Value {
    let entries: Vec<Value> = ozton_sim_core::games::ids()
        .iter()
        .map(|&id| match FieldRegistry::resolve(id) {
            Ok((_, spec)) => json!({
                "id": id,
                "spec_id": spec.id,
                "name": spec.name,
                "mode": spec.mode,
                "half_extents_m": spec.half_extents_m,
                "goals": spec.goals.len(),
                "toggles": spec.toggles.len(),
                "pieces": spec.pieces.len(),
            }),
            Err(err) => json!({
                "id": id,
                "error": err.to_string(),
            }),
        })
        .collect();
    json!({
        "fields": entries,
    })
}
