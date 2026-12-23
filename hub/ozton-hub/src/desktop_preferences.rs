//! Persisted desktop settings and recent projects.
use std::{fs, path::PathBuf};

use serde::{Deserialize, Serialize};

use crate::{theme, write_json, App};

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct Preferences {
    pub(crate) recent: Vec<PathBuf>,
    pub(crate) light: bool,
    pub(crate) last_project: Option<PathBuf>,
    pub(crate) accent: theme::Accent,
    pub(crate) scale: Option<f32>,
}

impl Preferences {
    pub(crate) fn ui_scale(&self) -> f32 {
        self.scale
            .filter(|v| v.is_finite())
            .unwrap_or(1.0)
            .clamp(0.8, 2.0)
    }
}

pub(crate) fn prefs_path() -> PathBuf {
    ozton_analysis::journal::settings_dir().join("settings.json")
}

impl Preferences {
    pub(crate) fn load() -> Self {
        fs::File::open(prefs_path())
            .ok()
            .and_then(|file| serde_json::from_reader(file).ok())
            .unwrap_or_default()
    }

    pub(crate) fn remember(&mut self, path: &std::path::Path) {
        self.recent.retain(|recent| recent != path);
        self.recent.insert(0, path.to_owned());
        self.recent.truncate(12);
        self.last_project = Some(path.to_owned());
    }
}

impl App {
    pub(crate) fn persist_preferences(&mut self) {
        let path = prefs_path();
        if let Some(parent) = path.parent() {
            if let Err(error) = fs::create_dir_all(parent) {
                self.fail(error);
                return;
            }
        }
        if let Err(error) = write_json(&path, &self.prefs) {
            self.fail(error);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recent_projects_are_unique_and_most_recent_first() {
        let mut prefs = Preferences::default();
        for i in 0..15 {
            prefs.remember(&PathBuf::from(i.to_string()));
        }
        prefs.remember(std::path::Path::new("5"));
        assert_eq!(prefs.recent.len(), 12);
        assert_eq!(prefs.last_project.as_ref(), prefs.recent.first());
        assert_eq!(prefs.recent[1], PathBuf::from("14"));
        assert_eq!(
            prefs.recent.iter().filter(|p| p.as_os_str() == "5").count(),
            1
        );
    }
}
