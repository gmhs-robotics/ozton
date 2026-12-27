//! Native Ozton engineering workspace.
#![recursion_limit = "256"]
mod error;
pub(crate) use error::HubError;
pub use ozton_analysis::log;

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
use ozton_analysis::project;
use ozton_scene::field_map;
pub(crate) use ui::Form;

pub fn run() {
    app::journal::initialize();
    shell::run();
    app::journal::event("INFO", "hub", "closed normally");
}

#[cfg(test)]
#[path = "../tests/hub.rs"]
mod hub;
