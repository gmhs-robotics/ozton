//! Distribution tasks run on the build host, including when cross-packaging macOS.
mod sdk;
mod themes;

use std::{io, path::PathBuf};

use clap::Parser;

pub(crate) type Result<T> = std::result::Result<T, Error>;

#[derive(Debug, thiserror::Error)]
pub(crate) enum Error {
    #[error(transparent)]
    Io(#[from] io::Error),
    #[error("{action}: {source}")]
    Operation {
        action: String,
        #[source]
        source: io::Error,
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

#[derive(Parser)]
enum Task {
    /// Generate the SwiftUI palettes from the built-in desktop themes.
    Themes {
        #[arg(long)]
        check: bool,
    },
    /// Assemble a standalone SDK from tracked files or a filtered Nix source.
    StageSdk {
        destination: PathBuf,
        #[arg(long)]
        filtered_source: Option<PathBuf>,
    },
}

fn main() -> Result<()> {
    match Task::parse() {
        Task::Themes { check } => themes::generate(check),
        Task::StageSdk {
            destination,
            filtered_source,
        } => sdk::stage(&destination, filtered_source.as_deref()),
    }
}
