//! One project draft shared across the graph workspace and simulation tabs.
mod batch;
mod curve;
pub(crate) mod graph;
mod history;
mod inspector;
mod palette;
mod preview;
mod profiles;
mod session;
mod spatial;
use ozton_sim_core::{behavior::*, field::judging::Phase, FieldSpec};
pub(crate) use palette::palette;
pub(crate) use session::Session;

use super::{FieldRegistry, Form, Path, PathBuf, SimRobotSpec};

#[derive(Default)]
pub(crate) struct Editor {
    pub game: super::ProjectGame,
    root: Option<PathBuf>,
    loaded: bool,
    history: history::History,
    saved: Library,
    draft: Library,
    pub name: String,
    pub new_name: String,
    pub renaming: bool,
    pub selected: String,
    pub open_requested: bool,
    pub hide_properties: bool,
    pub notice: String,
    pub route: String,
    routes: Vec<String>,
    starts: std::collections::BTreeMap<String, ozton_sim_core::spec::StartPoseSpec>,
    links: Vec<String>,
    field: Option<(String, FieldSpec)>,
    pub view: graph::View,
    pub preview: preview::Preview,
}
impl Editor {
    pub fn draft(&self) -> &Library {
        &self.draft
    }

    pub fn loaded(&self) -> bool {
        self.loaded
    }

    pub fn set_game(&mut self, game: super::ProjectGame) {
        if self.game != game {
            self.game = game;
            self.field = None;
            self.preview = Default::default();
        }
    }
    pub fn dirty(&self) -> bool {
        self.draft != self.saved
    }
    pub fn nodes(&self) -> &[Node] {
        self.draft
            .profiles
            .get(&self.name)
            .map_or(&[], |p| &p.nodes)
    }
    pub fn load_once(&mut self, root: &Path) {
        if self.root.as_deref() != Some(root) {
            self.root = Some(root.to_owned());
            self.loaded = false;
            self.load();
        }
    }
    pub fn select(&mut self, name: String) {
        self.renaming = false;
        self.name = name;
        self.selected.clear();
        self.view = Default::default();
    }
    pub fn load(&mut self) {
        let Some(root) = &self.root else { return };
        match super::ProjectGame::read(root) {
            Ok(game) => self.game = game,
            Err(error) => {
                self.notice = error.to_string();
                return;
            }
        }
        match Library::load(root) {
            Ok(lib) => {
                self.loaded = true;
                self.saved = lib.clone();
                self.draft = lib;
                self.routes.clear();
                self.links.clear();
                self.starts.clear();
                if let Ok(spec) = SimRobotSpec::discover(root) {
                    self.links = spec.bodies.into_iter().map(|b| b.id).collect();
                    self.starts = spec.start_poses;
                    self.routes.extend(self.starts.keys().cloned());
                }
                if self.routes.is_empty() {
                    self.routes.extend(super::DEFAULT_ROUTES.map(String::from))
                }
                self.routes.extend(self.draft.routes.keys().cloned());
                self.routes.sort();
                self.routes.dedup();
                if !self.routes.contains(&self.route) {
                    self.route = self.routes[0].clone()
                }
                let name = if self.draft.profiles.contains_key(&self.name) {
                    self.name.clone()
                } else {
                    self.draft
                        .profiles
                        .keys()
                        .next()
                        .cloned()
                        .unwrap_or_default()
                };
                self.select(name);
                self.history = Default::default();
                self.checkpoint();
                self.notice.clear();
            }
            Err(e) => self.notice = e.to_string(),
        }
    }
    pub fn save(&mut self) -> Result<(), crate::HubError> {
        self.checkpoint();
        let Some(root) = &self.root else {
            return Err("No project open".into());
        };
        match self.draft.save(root, &self.saved) {
            Ok(()) => {
                self.saved = self.draft.clone();
                self.notice.clear();
                Ok(())
            }
            Err(e) => {
                self.notice = e.to_string();
                Err(e.into())
            }
        }
    }
    fn assign(&mut self, name: &str, route: &str) {
        let names = self.draft.routes.entry(route.to_owned()).or_default();
        if names.iter().any(|n| n == name) {
            names.retain(|n| n != name)
        } else {
            names.push(name.into())
        }
    }
    fn assignment(&mut self, ui: &mut Form, route: &str, editable: bool) {
        let mut toggle = None;
        ui.enabled(editable, |ui| {
            for name in self.draft.profiles.keys() {
                let assigned = self.draft.assigned(route).contains(name);
                if ui.action(
                    true,
                    assigned,
                    format!("{} {name}", if assigned { "✓" } else { "+" }),
                ) {
                    toggle = Some(name.clone())
                }
            }
        });
        if editable {
            if let Some(name) = toggle {
                self.assign(&name, route)
            }
        }
        if self.dirty() {
            ui.weak("Save edits to use them on the next run.")
        }
    }
}
