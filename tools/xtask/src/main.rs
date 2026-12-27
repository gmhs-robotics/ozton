//! Distribution tasks run on the build host, including when cross-packaging macOS.
mod bindings;
mod mcp;
mod sdk;
mod student;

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
    /// Assemble a standalone SDK from tracked files or a filtered Nix source.
    StageSdk {
        destination: PathBuf,
        #[arg(long)]
        filtered_source: Option<PathBuf>,
    },
    /// Exercise an installed Ozton executable from an empty student directory.
    StudentWorkflow {
        binary: PathBuf,
        folder: PathBuf,
        #[arg(long)]
        init_only: bool,
    },
}

fn main() -> Result<()> {
    match Task::parse() {
        Task::Bindings { check } => bindings::generate(check),
        Task::StageSdk {
            destination,
            filtered_source,
        } => sdk::stage(&destination, filtered_source.as_deref()),
        Task::StudentWorkflow {
            binary,
            folder,
            init_only,
        } => student::verify(&binary, &folder, init_only),
    }
}
