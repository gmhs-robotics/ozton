//! Onshape REST client for the public OpenAPI catalog and version-pinned CAD reads.
mod auth;
mod config;
pub mod models;
mod operation;
mod operations;
mod reference;
mod transport;

use std::time::Duration;

pub use auth::sign_request;
pub use config::OnshapeConfig;
pub use operation::{Endpoint, Request, Response};
pub use operations::{API_VERSION, Operation, SCHEMA_VERSION};
pub use reference::{OnshapeRef, RevisionKind};
use serde::{Deserialize, de::DeserializeOwned};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Onshape API error: {0}")]
    Api(String),
    #[error("Invalid Onshape input: {0}")]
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
    bearer_token: Option<String>,
}

impl OnshapeClient {
    pub fn new(cfg: &OnshapeConfig) -> Self {
        let config = ureq::Agent::config_builder()
            .max_redirects(0)
            .http_status_as_error(false)
            .timeout_global(Some(Duration::from_secs(120)))
            .build();
        Self {
            cfg: cfg.clone(),
            agent: config.into(),
            bearer_token: None,
        }
    }

    /// Use an OAuth access token issued by Onshape. The caller owns token refresh.
    pub fn with_bearer_token(mut self, token: impl Into<String>) -> Self {
        self.bearer_token = Some(token.into());
        self
    }

    pub fn assembly(&self, r: &OnshapeRef) -> Result<models::OnshapeAssembly, Error> {
        self.get_assembly(r)
    }

    pub fn assembly_mass_properties(
        &self,
        r: &OnshapeRef,
    ) -> Result<models::OnshapeMassProperties, Error> {
        self.get_mass_properties(r)
    }

    pub fn part_studio_features(
        &self,
        r: &OnshapeRef,
    ) -> Result<models::PartStudioFeatures, Error> {
        self.get_part_studio_features(r)
    }

    pub fn get_assembly<T: DeserializeOwned>(&self, r: &OnshapeRef) -> Result<T, Error> {
        let request = cad_request(Operation::GetAssemblyDefinition, r)
            .query("includeMateFeatures", true)
            .query("includeMateConnectors", true)
            .query("includeNonSolids", true);
        self.read_cad(r, request, "json", |bytes| {
            Ok(serde_json::from_slice(bytes)?)
        })
    }

    pub fn get_element_name(&self, r: &OnshapeRef) -> Result<Option<String>, Error> {
        #[derive(Deserialize)]
        struct Element {
            #[serde(default)]
            name: String,
        }
        let request = Operation::GetElementsInDocument
            .request()
            .api_version(CAD_API_VERSION)
            .path("did", &r.document_id)
            .path("wvm", r.wvm_type.as_str())
            .path("wvmid", &r.wvm_id)
            .query("elementId", &r.element_id)
            .accept("application/json");
        self.read_cad(r, request, "json", |bytes| {
            let items: Vec<Element> = serde_json::from_slice(bytes)?;
            Ok(items
                .into_iter()
                .map(|element| element.name.trim().to_owned())
                .find(|name| !name.is_empty()))
        })
    }

    pub fn get_mass_properties<T: DeserializeOwned>(&self, r: &OnshapeRef) -> Result<T, Error> {
        let request = cad_request(Operation::GetAssemblyMassProperties, r);
        self.read_cad(r, request, "json", |bytes| {
            Ok(serde_json::from_slice(bytes)?)
        })
    }

    pub fn export_glb(&self, r: &OnshapeRef) -> Result<Vec<u8>, Error> {
        // This synchronous v10 assembly export is absent from the v17 public catalog.
        static ASSEMBLY_GLB: Endpoint = Endpoint {
            id: "exportAssemblyGlb",
            method: "GET",
            path: "/assemblies/d/{did}/{wvm}/{wvmid}/e/{eid}/gltf",
            required_query: &[],
            required_headers: &[],
            requires_body: false,
        };
        let request =
            cad_element_request(Request::new(&ASSEMBLY_GLB), r).accept("model/gltf-binary");
        self.read_cad(r, request, "glb", |bytes| {
            if !bytes.starts_with(b"glTF") {
                return Err(Error::Api(
                    "Onshape GLB export returned a non-binary model".into(),
                ));
            }
            Ok(bytes.to_vec())
        })
    }

    pub fn get_part_studio_features<T: DeserializeOwned>(
        &self,
        r: &OnshapeRef,
    ) -> Result<T, Error> {
        let request =
            cad_request(Operation::GetPartStudioFeatures, r).query("noSketchGeometry", true);
        self.read_cad(r, request, "json", |bytes| {
            Ok(serde_json::from_slice(bytes)?)
        })
    }
}

fn cad_request(operation: Operation, reference: &OnshapeRef) -> Request {
    cad_element_request(operation.request(), reference).accept("application/json")
}

const CAD_API_VERSION: u16 = 10;

fn cad_element_request(request: Request, reference: &OnshapeRef) -> Request {
    request
        .api_version(CAD_API_VERSION)
        .path("did", &reference.document_id)
        .path("wvm", reference.wvm_type.as_str())
        .path("wvmid", &reference.wvm_id)
        .path("eid", &reference.element_id)
}
