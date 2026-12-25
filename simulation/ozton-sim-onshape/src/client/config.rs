use std::{
    env, fs,
    path::{Path, PathBuf},
};

use serde::Deserialize;

use crate::ImportError;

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
    /// Use an explicit environment pair or the per-user credentials for cad.onshape.com.
    pub fn load() -> Result<Self, ImportError> {
        if env::var_os(ACCESS_KEY).is_some_and(|value| !value.is_empty())
            || env::var_os(SECRET_KEY).is_some_and(|value| !value.is_empty())
        {
            return Self::from_env();
        }

        let config_home = env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .filter(|dir| dir.is_absolute())
            .or_else(|| env::home_dir().map(|home| home.join(".config")))
            .ok_or_else(|| {
                ImportError::Api("cannot locate the user configuration directory".into())
            })?;
        Self::load_from_file(&config_home.join("ozton/onshape.json"))
    }

    pub(super) fn load_from_file(path: &Path) -> Result<Self, ImportError> {
        let bytes = fs::read(path).map_err(|error| {
            ImportError::Api(format!(
                "cannot read Onshape credentials at {} ({error})",
                path.display()
            ))
        })?;
        let saved: SavedCredentials = serde_json::from_slice(&bytes).map_err(|_| {
            ImportError::Api(format!(
                "invalid Onshape credentials file at {}",
                path.display()
            ))
        })?;
        if saved.access_key.trim().is_empty() || saved.secret_key.trim().is_empty() {
            return Err(ImportError::Api(format!(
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

    pub fn from_env() -> Result<Self, ImportError> {
        let key = |name| {
            env::var(name)
                .ok()
                .filter(|value| !value.is_empty())
                .ok_or_else(|| ImportError::Api(format!("missing {name}")))
        };
        Ok(Self {
            access_key: key(ACCESS_KEY)?,
            secret_key: key(SECRET_KEY)?,
            base_url: env::var("ONSHAPE_BASE_URL").unwrap_or_else(|_| DEFAULT_ORIGIN.into()),
            cache_dir: None,
        })
    }
}
