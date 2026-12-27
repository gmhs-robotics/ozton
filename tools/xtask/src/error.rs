use std::io;

pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Io(#[from] io::Error),
    #[error("{action}: {source}")]
    Operation {
        action: String,
        #[source]
        source: io::Error,
    },
    #[error("invalid response to {command}: {source}")]
    Response {
        command: String,
        #[source]
        source: serde_json::Error,
    },
    #[error(transparent)]
    Manifest(#[from] toml_edit::TomlError),
    #[error(transparent)]
    Path(#[from] std::path::StripPrefixError),
    #[error(transparent)]
    Encoding(#[from] std::str::Utf8Error),
    #[error(transparent)]
    Walk(#[from] walkdir::Error),
    #[error("{0}")]
    Missing(&'static str),
    #[error("{0}")]
    Check(String),
}
