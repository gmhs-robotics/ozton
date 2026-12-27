use std::{
    env, fs,
    path::{Path, PathBuf},
};

use serde::Deserialize;

use crate::Error;

const ACCESS_KEY: &str = "ONSHAPE_ACCESS_KEY";
const SECRET_KEY: &str = "ONSHAPE_SECRET_KEY";
const DEFAULT_ORIGIN: &str = "https://cad.onshape.com";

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
            base_url: DEFAULT_ORIGIN.into(),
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
}

impl OnshapeConfig {
    pub fn load_from_file(path: &Path) -> Result<Self, Error> {
        let bytes = fs::read(path).map_err(|error| {
            Error::Api(format!(
                "cannot read Onshape credentials at {} ({error})",
                path.display()
            ))
        })?;
        let saved: SavedCredentials = serde_json::from_slice(&bytes).map_err(|_| {
            Error::Api(format!(
                "invalid Onshape credentials file at {}",
                path.display()
            ))
        })?;
        if saved.access_key.trim().is_empty() || saved.secret_key.trim().is_empty() {
            return Err(Error::Api(format!(
                "Onshape credentials at {} require a nonempty access_key and secret_key",
                path.display()
            )));
        }
        Ok(Self {
            access_key: saved.access_key,
            secret_key: saved.secret_key,
            ..Self::default()
        })
    }

    pub fn from_env() -> Result<Self, Error> {
        let key = |name| {
            env::var(name)
                .ok()
                .filter(|value| !value.is_empty())
                .ok_or_else(|| Error::Api(format!("missing {name}")))
        };
        Ok(Self {
            access_key: key(ACCESS_KEY)?,
            secret_key: key(SECRET_KEY)?,
            base_url: env::var("ONSHAPE_BASE_URL").unwrap_or_else(|_| DEFAULT_ORIGIN.into()),
            cache_dir: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn utc_dates() {
        use std::time::{Duration, UNIX_EPOCH};
        assert_eq!(
            httpdate::fmt_http_date(UNIX_EPOCH),
            "Thu, 01 Jan 1970 00:00:00 GMT"
        );
        assert_eq!(
            httpdate::fmt_http_date(UNIX_EPOCH + Duration::from_secs(951827696)),
            "Tue, 29 Feb 2000 12:34:56 GMT"
        );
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
