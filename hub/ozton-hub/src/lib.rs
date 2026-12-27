//! Native Ozton engineering workspace.
#![recursion_limit = "256"]
mod error;
pub(crate) use error::HubError;
pub use ozton_workspace::log;

pub(crate) mod app;
mod brain_screen;
mod build_progress;
mod clipboard;
mod companion;
pub(crate) mod geometry;
mod models;
mod render3d;
pub(crate) mod replay;
mod scene;
pub(crate) mod shell;
pub(crate) mod sim;
mod sim_events;
pub(crate) mod terminal;
pub(crate) mod theme;
pub(crate) mod ui;
pub(crate) mod workspaces;

pub(crate) use app::{open_dialog, preferences::prefs_path, storage::write_json, value_ui, App};
use ozton_scene::field_map;
use ozton_workspace::project;
pub(crate) use ui::Form;

pub fn mcp_settings() -> std::io::Result<ozton_mcp::mcp::Settings> {
    match std::fs::File::open(prefs_path()) {
        Ok(file) => Ok(serde_json::from_reader::<_, app::preferences::Preferences>(file)?.mcp),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Default::default()),
        Err(e) => Err(e),
    }
}

pub fn run(ipc: ozton_workspace::instance::HubServer, paths: Vec<std::path::PathBuf>) {
    app::journal::initialize();
    ozton_mcp::diagnostics::attach(app::journal::path(), |level, message| {
        app::journal::event(level, "mcp", message);
    });
    shell::run(ipc, paths);
    app::journal::event("INFO", "hub", "closed normally");
}

#[cfg(test)]
#[path = "../tests/hub.rs"]
mod hub;
