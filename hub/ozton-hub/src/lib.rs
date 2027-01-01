//! Native Ozton engineering workspace.
#![recursion_limit = "256"]
mod error;
pub(crate) use error::HubError;
pub use ozton_workspace::log;

pub(crate) mod app;
mod brain_screen;
mod build_progress {
    //! Progress shared by the simulator and firmware build panels.
    use ozton_analysis::deploy::cargo_progress;

    #[derive(Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
    pub(crate) enum Phase {
        #[default]
        Preparing,
        Compiling,
        Finished,
        Staged,
        Uploading,
    }

    #[derive(Default)]
    pub(crate) struct BuildProgress {
        pub phase: Phase,
        artifacts: usize,
        units: Option<(u32, u32)>,
    }

    impl BuildProgress {
        pub fn observe(&mut self, line: &str) {
            let phase = if let Some(counts) = cargo_progress(line) {
                self.units = Some(counts);
                Phase::Compiling
            } else if line.starts_with("Cargo artifact: ") {
                self.artifacts += 1;
                Phase::Compiling
            } else if line.starts_with("Cargo build finished") {
                Phase::Finished
            } else if line.starts_with("Staged ") && line.contains("SHA-256") {
                Phase::Staged
            } else if line.starts_with("Uploading staged ") {
                Phase::Uploading
            } else {
                return;
            };
            // stdout and stderr can report the last few events in either order.
            self.phase = self.phase.max(phase);
        }

        pub fn fraction(&self) -> Option<f32> {
            let (done, total) = self.units?;
            (self.phase == Phase::Compiling).then_some(done as f32 / total as f32)
        }

        pub fn counts(&self) -> String {
            self.units.map_or_else(
                || match self.artifacts {
                    1 => "1 artifact reported".to_owned(),
                    count => format!("{count} artifacts reported"),
                },
                |(done, total)| format!("{done}/{total} units"),
            )
        }
    }
}
mod clipboard {
    //! Desktop copy actions share GPUI's platform clipboard and selection lifetime.
    use gpui::{App, ClipboardItem};

    pub fn set_text(cx: &App, text: &str) {
        cx.write_to_clipboard(ClipboardItem::new_string(text.to_owned()));
    }
}
mod companion;
pub(crate) mod geometry;
mod models;
mod render3d;
pub(crate) mod replay;
mod scene;
pub(crate) mod shell;
pub(crate) mod sim;
mod sim_events {
    pub use ozton_scene::simulation::*;
    use ozton_simulator::MatchMode;

    use crate::{log::Session, scene::FieldLayout};

    pub fn field_layout(id: &str) -> Option<FieldLayout> {
        Some(mode_layout(
            ozton_simulator::FieldRegistry::builtin(id)?.mode,
        ))
    }
    fn mode_layout(mode: MatchMode) -> FieldLayout {
        match mode {
            MatchMode::Practice => FieldLayout::Empty,
            MatchMode::DriverSkills | MatchMode::CodingSkills => FieldLayout::Skills,
            MatchMode::HeadToHead => FieldLayout::Match,
        }
    }

    fn context(session: &Session) -> Option<&crate::log::Row> {
        session
            .rows
            .iter()
            .take_while(|row| row.time.is_none())
            .find(|row| {
                row.kind == "STREAM_CONTEXT"
                    && (!row.text("field").is_empty() || !row.text("game").is_empty())
            })
    }
    pub fn recorded_game_id(session: &Session) -> Option<String> {
        if let Some(id) = context(session)
            .map(|row| row.text("game"))
            .filter(|id| !id.is_empty())
        {
            return Some(id.to_owned());
        }
        Some(sim_score_at(session, session.duration)?.game_id).filter(|id| !id.is_empty())
    }

    /// Returns a score breakdown only when the active layout matches a scored recording.
    pub fn competition_score_at(
        session: &Session,
        t: f64,
        layout: Option<crate::scene::FieldLayout>,
    ) -> Option<ozton_simulator::ScoreRecord> {
        let score = sim_score_at(session, t)?;
        score_matches(&score, layout).then_some(score)
    }

    pub(crate) fn score_matches(
        score: &ozton_simulator::ScoreRecord,
        layout: Option<FieldLayout>,
    ) -> bool {
        let recorded = field_layout(&score.field_id).unwrap_or_else(|| mode_layout(score.mode));
        recorded != FieldLayout::Empty && layout.is_none_or(|l| l == recorded)
    }
}
pub(crate) mod terminal;
pub(crate) mod theme;
pub(crate) mod ui;
pub(crate) mod workspaces;

pub(crate) use app::{preferences::prefs_path, storage::write_json, value_ui, App};
use ozton_scene::field_map;
use ozton_workspace::project;
pub(crate) use ui::Form;

pub fn run(ipc: ozton_workspace::instance::HubServer, paths: Vec<std::path::PathBuf>) {
    app::journal::initialize();
    ozton_mcp::diagnostics::attach(app::journal::path(), |level, message| {
        app::journal::event(level, "mcp", message);
    });
    shell::run(ipc, paths);
    app::journal::event("INFO", "hub", "closed normally");
}
