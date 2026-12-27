//! Signed Onshape REST reads. Supply a Serde response type for the document fields you need.
//! Pin workspace responses before fetching related geometry and mass properties.
mod auth;
mod config;
mod reference;
mod transport;

use std::time::Duration;

pub use auth::sign_request;
pub use config::OnshapeConfig;
pub use reference::OnshapeRef;
use serde::{Deserialize, de::DeserializeOwned};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Onshape API error: {0}")]
    Api(String),
    #[error("Invalid assembly input: {0}")]
    Invalid(String),
    #[error("Onshape API error: HTTP {0}")]
    Status(u16),
    #[error("Onshape API error: unsafe or invalid redirect")]
    Redirect,
    #[error("Onshape API error: too many redirects")]
    RedirectLimit,
}

pub struct OnshapeClient {
    cfg: OnshapeConfig,
    agent: ureq::Agent,
}

impl OnshapeClient {
    pub fn new(cfg: &OnshapeConfig) -> Self {
        let config = ureq::Agent::config_builder()
            .max_redirects(0)
            .timeout_global(Some(Duration::from_secs(120)))
            .build();
        Self {
            cfg: cfg.clone(),
            agent: config.into(),
        }
    }

    pub fn get_assembly<T: DeserializeOwned>(&self, r: &OnshapeRef) -> Result<T, Error> {
        let path = format!(
            "/api/v10/assemblies/d/{}/{}/{}/e/{}",
            r.document_id, r.wvm_type, r.wvm_id, r.element_id
        );
        self.get_path(
            r,
            &path,
            "includeMateFeatures=true&includeMateConnectors=true&includeNonSolids=true",
            "application/json",
            "json",
            |b| Ok(serde_json::from_slice(b)?),
        )
    }

    pub fn get_element_name(&self, r: &OnshapeRef) -> Result<Option<String>, Error> {
        #[derive(Deserialize)]
        struct Elem {
            #[serde(default)]
            name: String,
        }
        let path = format!(
            "/api/v10/documents/d/{}/{}/{}/elements",
            r.document_id, r.wvm_type, r.wvm_id
        );
        let query = format!("elementId={}", r.element_id);
        self.get_path(r, &path, &query, "application/json", "json", |b| {
            let items: Vec<Elem> = serde_json::from_slice(b)?;
            Ok(items
                .into_iter()
                .map(|e| e.name.trim().to_owned())
                .find(|s| !s.is_empty()))
        })
    }

    pub fn get_mass_properties<T: DeserializeOwned>(&self, r: &OnshapeRef) -> Result<T, Error> {
        let path = format!(
            "/api/v10/assemblies/d/{}/{}/{}/e/{}/massproperties",
            r.document_id, r.wvm_type, r.wvm_id, r.element_id
        );
        self.get_path(r, &path, "", "application/json", "json", |b| {
            Ok(serde_json::from_slice(b)?)
        })
    }

    pub fn export_glb(&self, r: &OnshapeRef) -> Result<Vec<u8>, Error> {
        let path = format!(
            "/api/v10/assemblies/d/{}/{}/{}/e/{}/gltf",
            r.document_id, r.wvm_type, r.wvm_id, r.element_id
        );
        self.get_path(r, &path, "", "model/gltf-binary", "glb", |b| {
            if !b.starts_with(b"glTF") {
                return Err(Error::Api(
                    "Onshape GLB export returned a non-binary model".into(),
                ));
            }
            Ok(b.to_vec())
        })
    }

    pub fn get_part_studio_features<T: DeserializeOwned>(
        &self,
        r: &OnshapeRef,
    ) -> Result<T, Error> {
        let path = format!(
            "/api/v10/partstudios/d/{}/{}/{}/e/{}/features",
            r.document_id, r.wvm_type, r.wvm_id, r.element_id
        );
        self.get_path(
            r,
            &path,
            "noSketchGeometry=true",
            "application/json",
            "json",
            |bytes| Ok(serde_json::from_slice(bytes)?),
        )
    }
}
