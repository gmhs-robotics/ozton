//! Minimal signed, read-only Onshape REST client with shared per-user credential loading.
use std::{
    env, fs,
    path::{Path, PathBuf},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use base64::{Engine, engine::general_purpose::STANDARD};
use hmac::{Hmac, Mac};
use serde::Deserialize;
use sha2::{Digest, Sha256};

use crate::{ImportError, OnshapeAssembly, OnshapeMassProperties, OnshapeRef};

#[derive(Clone)]
pub struct OnshapeConfig {
    pub access_key: String,
    pub secret_key: String,
    pub base_url: String,
    pub cache_dir: Option<PathBuf>,
}

impl Default for OnshapeConfig {
    fn default() -> Self {
        Self {
            access_key: String::new(),
            secret_key: String::new(),
            base_url: "https://cad.onshape.com".into(),
            cache_dir: None,
        }
    }
}

#[derive(Deserialize)]
struct SavedCredentials {
    #[serde(alias = "accessKey")]
    access_key: String,
    #[serde(alias = "secretKey")]
    secret_key: String,
    #[serde(default, alias = "baseUrl")]
    base_url: Option<String>,
}

impl OnshapeConfig {
    /// Default per-user Onshape credentials path (`~/.config/ozton/onshape.json`).
    pub fn default_config_path() -> Option<PathBuf> {
        if let Some(xdg) = env::var_os("XDG_CONFIG_HOME").filter(|v| !v.is_empty()) {
            return Some(PathBuf::from(xdg).join("ozton/onshape.json"));
        }
        env::var_os("HOME")
            .filter(|v| !v.is_empty())
            .map(|home| PathBuf::from(home).join(".config/ozton/onshape.json"))
    }

    /// Load credentials from complete explicit environment override (`ONSHAPE_ACCESS_KEY` +
    /// `ONSHAPE_SECRET_KEY`), falling back to `~/.config/ozton/onshape.json`.
    pub fn load() -> Result<Self, ImportError> {
        let ak = env::var("ONSHAPE_ACCESS_KEY").ok().filter(|s| !s.trim().is_empty());
        let sk = env::var("ONSHAPE_SECRET_KEY").ok().filter(|s| !s.trim().is_empty());
        match (ak, sk) {
            (Some(access_key), Some(secret_key)) => Ok(Self {
                access_key: access_key.trim().to_owned(),
                secret_key: secret_key.trim().to_owned(),
                base_url: env::var("ONSHAPE_BASE_URL")
                    .ok()
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or_else(|| Self::default().base_url),
                cache_dir: None,
            }),
            (Some(_), None) | (None, Some(_)) => Err(ImportError::Api(
                "Set both ONSHAPE_ACCESS_KEY and ONSHAPE_SECRET_KEY, or unset both to use ~/.config/ozton/onshape.json".into(),
            )),
            (None, None) => {
                let path = Self::default_config_path().ok_or_else(|| {
                    ImportError::Api(
                        "Missing Onshape credentials: set ONSHAPE_ACCESS_KEY/ONSHAPE_SECRET_KEY or create ~/.config/ozton/onshape.json".into(),
                    )
                })?;
                Self::load_from_file(&path)
            }
        }
    }

    pub fn load_from_file(path: &Path) -> Result<Self, ImportError> {
        let text = fs::read_to_string(path).map_err(|_| {
            ImportError::Api(format!(
                "Missing Onshape credentials at {} (and ONSHAPE_ACCESS_KEY/ONSHAPE_SECRET_KEY unset)",
                path.display()
            ))
        })?;
        let saved: SavedCredentials = serde_json::from_str(&text).map_err(|e| {
            ImportError::Api(format!(
                "Invalid Onshape credentials file {}: {e}",
                path.display()
            ))
        })?;
        if saved.access_key.trim().is_empty() || saved.secret_key.trim().is_empty() {
            return Err(ImportError::Api(format!(
                "Onshape credentials file {} has empty access_key or secret_key",
                path.display()
            )));
        }
        Ok(Self {
            access_key: saved.access_key.trim().to_owned(),
            secret_key: saved.secret_key.trim().to_owned(),
            base_url: saved
                .base_url
                .filter(|s| !s.trim().is_empty())
                .unwrap_or_else(|| Self::default().base_url),
            cache_dir: None,
        })
    }
}

impl OnshapeRef {
    pub fn parse_url(url: &str) -> Result<Self, ImportError> {
        let invalid = || {
            ImportError::Invalid(
                "expected an Onshape document element URL (https://cad.onshape.com/documents/<did>/{w|v|m}/<id>/e/<eid>)".into(),
            )
        };
        let uri = url
            .trim()
            .split('#')
            .next()
            .unwrap_or_default()
            .parse::<ureq::http::Uri>()
            .map_err(|_| invalid())?;
        if uri.scheme_str() != Some("https") || uri.host().is_none() {
            return Err(invalid());
        }
        let parts = uri.path().trim_matches('/').split('/').collect::<Vec<_>>();
        let ["documents", did, wvm, id, "e", eid] = parts.as_slice() else {
            return Err(invalid());
        };
        let r = Self {
            document_id: (*did).to_string(),
            wvm_type: (*wvm).to_string(),
            wvm_id: (*id).to_string(),
            element_id: (*eid).to_string(),
        };
        r.validate()?;
        Ok(r)
    }

    pub fn canonical_url(&self, base_url: &str) -> String {
        format!(
            "{}/documents/{}/{}/{}/e/{}",
            base_url.trim_end_matches('/'),
            self.document_id,
            self.wvm_type,
            self.wvm_id,
            self.element_id
        )
    }

    pub(crate) fn pin_workspace(&self, microversion: &str) -> Result<Self, ImportError> {
        if self.wvm_type != "w" {
            return Ok(self.clone());
        }
        let pinned = Self {
            wvm_type: "m".into(),
            wvm_id: microversion.into(),
            ..self.clone()
        };
        pinned.validate().map_err(|_| {
            ImportError::Api(
                "Onshape assembly response is missing a valid document microversion".into(),
            )
        })?;
        Ok(pinned)
    }

    fn validate(&self) -> Result<(), ImportError> {
        if !matches!(self.wvm_type.as_str(), "w" | "v" | "m")
            || [&self.document_id, &self.wvm_id, &self.element_id]
                .iter()
                .any(|s| {
                    s.is_empty()
                        || !s
                            .bytes()
                            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_'))
                })
        {
            return Err(ImportError::Invalid(
                "invalid Onshape document, revision, or element ID".into(),
            ));
        }
        Ok(())
    }
}

/// Value of the Authorization header. Pass the already-encoded query without '?'.
pub fn sign_request(
    cfg: &OnshapeConfig,
    method: &str,
    nonce: &str,
    date: &str,
    content_type: &str,
    path: &str,
    query: &str,
) -> String {
    let canonical =
        format!("{method}\n{nonce}\n{date}\n{content_type}\n{path}\n{query}\n").to_lowercase();
    let mut mac =
        Hmac::<Sha256>::new_from_slice(cfg.secret_key.as_bytes()).expect("HMAC accepts any key");
    mac.update(canonical.as_bytes());
    format!(
        "On {}:HmacSHA256:{}",
        cfg.access_key,
        STANDARD.encode(mac.finalize().into_bytes())
    )
}

fn http_date(secs: u64) -> String {
    let mut days = secs / 86400;
    let weekday = ["Thu", "Fri", "Sat", "Sun", "Mon", "Tue", "Wed"][(days % 7) as usize];
    let mut year = 1970;
    let leap = |y: u64| y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400));
    while days >= 365 + u64::from(leap(year)) {
        days -= 365 + u64::from(leap(year));
        year += 1;
    }
    let mut month = 0;
    let lengths = [
        31,
        28 + u64::from(leap(year)),
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    while days >= lengths[month] {
        days -= lengths[month];
        month += 1;
    }
    let name = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ][month];
    format!(
        "{weekday}, {:02} {name} {year} {:02}:{:02}:{:02} GMT",
        days + 1,
        secs / 3600 % 24,
        secs / 60 % 60,
        secs % 60
    )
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

    pub fn get_assembly(&self, r: &OnshapeRef) -> Result<OnshapeAssembly, ImportError> {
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

    pub fn get_element_name(&self, r: &OnshapeRef) -> Result<Option<String>, ImportError> {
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

    pub fn get_mass_properties(
        &self,
        r: &OnshapeRef,
    ) -> Result<OnshapeMassProperties, ImportError> {
        let path = format!(
            "/api/v10/assemblies/d/{}/{}/{}/e/{}/massproperties",
            r.document_id, r.wvm_type, r.wvm_id, r.element_id
        );
        self.get_path(r, &path, "", "application/json", "json", |b| {
            Ok(serde_json::from_slice(b)?)
        })
    }

    pub fn export_glb(&self, r: &OnshapeRef) -> Result<Vec<u8>, ImportError> {
        let path = format!(
            "/api/v10/assemblies/d/{}/{}/{}/e/{}/gltf",
            r.document_id, r.wvm_type, r.wvm_id, r.element_id
        );
        self.get_path(r, &path, "", "model/gltf-binary", "glb", |b| {
            if !b.starts_with(b"glTF") {
                return Err(ImportError::Api(
                    "Onshape GLB export returned a non-binary model".into(),
                ));
            }
            Ok(b.to_vec())
        })
    }

    fn get_path<T>(
        &self,
        r: &OnshapeRef,
        path: &str,
        query: &str,
        accept: &str,
        ext: &str,
        decode: impl Fn(&[u8]) -> Result<T, ImportError>,
    ) -> Result<T, ImportError> {
        r.validate()?;
        let base = self.cfg.base_url.trim_end_matches('/');
        let invalid = || ImportError::Api("invalid Onshape HTTPS origin".into());
        let base_uri = base.parse::<ureq::http::Uri>().map_err(|_| invalid())?;
        let local = matches!(base_uri.host(), Some("localhost" | "127.0.0.1" | "[::1]"))
            && base_uri.scheme_str() == Some("http");
        if !(local || base_uri.scheme_str() == Some("https"))
            || base_uri.authority().is_none_or(|a| a.as_str().contains('@'))
            || base_uri.path() != "/"
            || base_uri.query().is_some()
        {
            return Err(invalid());
        }
        let initial_url = if query.is_empty() {
            format!("{base}{path}")
        } else {
            format!("{base}{path}?{query}")
        };
        let cache = self
            .cfg
            .cache_dir
            .as_ref()
            .filter(|_| r.wvm_type != "w")
            .map(|dir| dir.join(format!("{:x}.{ext}", Sha256::digest(&initial_url))));
        if let Some(file) = &cache
            && let Ok(bytes) = fs::read(file)
        {
            return decode(&bytes);
        }

        let bytes = self.fetch_with_redirects(&initial_url, &base_uri, accept)?;
        let result = decode(&bytes)?;
        if let Some(file) = cache {
            if let Some(parent) = file.parent() {
                fs::create_dir_all(parent)?;
            }
            let tmp = file.with_extension(format!("tmp-{}", std::process::id()));
            fs::write(&tmp, &bytes)?;
            fs::rename(tmp, file)?;
        }
        Ok(result)
    }

    fn fetch_with_redirects(
        &self,
        initial_url: &str,
        base_uri: &ureq::http::Uri,
        accept: &str,
    ) -> Result<Vec<u8>, ImportError> {
        use std::sync::atomic::{AtomicU64, Ordering};
        static SERIAL: AtomicU64 = AtomicU64::new(0);

        let mut current = initial_url.to_owned();
        for _ in 0..5 {
            let uri = current
                .parse::<ureq::http::Uri>()
                .map_err(|_| ImportError::Api("invalid redirect URI".into()))?;
            let same_origin = uri.scheme_str() == base_uri.scheme_str()
                && uri.authority().map(|a| a.as_str()) == base_uri.authority().map(|a| a.as_str());
            let mut req = self.agent.get(&current).header("Accept", accept);
            if same_origin {
                let now = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map_err(|_| ImportError::Api("invalid system clock".into()))?;
                let date = http_date(now.as_secs());
                let mut mac = Hmac::<Sha256>::new_from_slice(self.cfg.secret_key.as_bytes())
                    .expect("HMAC accepts any key");
                mac.update(&now.as_nanos().to_be_bytes());
                mac.update(&SERIAL.fetch_add(1, Ordering::Relaxed).to_be_bytes());
                mac.update(&std::process::id().to_be_bytes());
                let nonce = format!("{:x}", mac.finalize().into_bytes())[..32].to_owned();
                let ct = "application/json";
                let auth = sign_request(
                    &self.cfg,
                    "GET",
                    &nonce,
                    &date,
                    ct,
                    uri.path(),
                    uri.query().unwrap_or(""),
                );
                req = req
                    .header("On-Nonce", &nonce)
                    .header("Date", &date)
                    .header("Content-Type", ct)
                    .header("Authorization", auth);
            }
            let mut response = req.call().map_err(|e| {
                ImportError::Api(match e {
                    ureq::Error::StatusCode(code) => format!("HTTP {code}"),
                    _ => "Onshape API request failed".into(),
                })
            })?;
            let status = response.status().as_u16();
            if matches!(status, 301 | 302 | 303 | 307 | 308) {
                let Some(loc) = response.headers().get("location").and_then(|v| v.to_str().ok())
                else {
                    return Err(ImportError::Api(format!("HTTP {status} without Location")));
                };
                current = if loc.starts_with("http://") || loc.starts_with("https://") {
                    loc.to_owned()
                } else {
                    format!(
                        "{}{}",
                        self.cfg.base_url.trim_end_matches('/'),
                        if loc.starts_with('/') {
                            loc.to_owned()
                        } else {
                            format!("/{loc}")
                        }
                    )
                };
                continue;
            }
            if !response.status().is_success() {
                return Err(ImportError::Api(format!("HTTP {status}")));
            }
            return response
                .body_mut()
                .with_config()
                .limit(512 * 1024 * 1024)
                .read_to_vec()
                .map_err(|_| ImportError::Api("failed to read Onshape response".into()));
        }
        Err(ImportError::Api("too many Onshape redirects".into()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn utc_dates() {
        assert_eq!(http_date(0), "Thu, 01 Jan 1970 00:00:00 GMT");
        assert_eq!(http_date(951827696), "Tue, 29 Feb 2000 12:34:56 GMT");
    }

    #[test]
    fn loads_saved_credentials_file_with_snake_or_camel_keys() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("onshape.json");
        fs::write(&file, r#"{"accessKey":"ak123","secretKey":"sk456"}"#).unwrap();
        let cfg = OnshapeConfig::load_from_file(&file).unwrap();
        assert_eq!(cfg.access_key, "ak123");
        assert_eq!(cfg.secret_key, "sk456");
        assert_eq!(cfg.base_url, "https://cad.onshape.com");
    }
}
