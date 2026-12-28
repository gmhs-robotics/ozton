//! Distribution tasks run on the build host, including when cross-packaging macOS.
mod bindings;
mod sdk;
mod themes;

use std::path::PathBuf;

mod error;
use clap::Parser;
use error::Result;

#[derive(Parser)]
enum Task {
    /// Generate Rust and Swift OZLOG bindings, or check for stale output.
    Bindings {
        #[arg(long)]
        check: bool,
    },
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
        Task::Bindings { check } => bindings::generate(check),
        Task::StageSdk {
            destination,
            filtered_source,
        } => sdk::stage(&destination, filtered_source.as_deref()),
    }
}
