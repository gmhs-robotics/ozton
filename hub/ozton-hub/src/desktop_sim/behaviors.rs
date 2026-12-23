//! Project-owned behavior profiles and live execution inspector.
mod batch;
mod curve;
mod graph;
mod inspector;
mod palette;
mod spatial;
use std::time::{Duration, Instant};

use ozton_sim_core::{behavior::*, field::judging::Phase, FieldSpec};

use super::{FieldRegistry, Form, Path, PathBuf};
#[derive(Default)]
pub(super) struct Editor {
    pub batch: batch::Sweep,
    loaded: bool,
    saved: Library,
    draft: Library,
    name: String,
    new_name: String,
    selected: String,
    drag: Option<(String, [f32; 2])>,
    wire: Option<String>,
    pub links: Vec<String>,
    pub stress: bool,
    notice: String,
    field: Option<(String, FieldSpec)>,
    report: Report,
    trace: Option<PathBuf>,
    last: Option<Instant>,
    length: u64,
}
impl Editor {
    fn load(&mut self, root: &Path) {
        self.loaded = true;
        match Library::load(root) {
            Ok(lib) => {
                self.saved = lib.clone();
                self.draft = lib;
                self.name = self
                    .draft
                    .profiles
                    .keys()
                    .next()
                    .cloned()
                    .unwrap_or_default();
                self.selected.clear();
                self.wire = None;
                self.notice.clear();
            }
            Err(e) => self.notice = e,
        }
    }
    pub fn panel(
        &mut self,
        ui: &mut Form,
        root: &Path,
        route: &str,
        field: &str,
        capture: Option<&Path>,
        running: bool,
    ) {
        ui.card_section("Behavior profiles", false, |ui| {
            if !self.loaded {
                self.load(root)
            }
            if self.field.as_ref().is_none_or(|(id, _)| id != field) {
                self.field = FieldRegistry::resolve(field)
                    .ok()
                    .map(|(_, spec)| (field.into(), spec));
            }
            self.monitor(ui, capture);
            ui.strong(format!("Route · {route}"));
            if running {
                ui.weak("Edits apply to the next run.")
            }
            ui.enabled(!running, |ui| {
                ui.toggle(
                    &mut self.stress,
                    "Stress test · unlimited profile inventory",
                );
            });
            if self.stress {
                ui.colored_label(ui.p.danger, "Characterization only · scores are unofficial");
            }
            ui.row(|ui| {
                if ui.button("Reload") {
                    self.load(root)
                }
                if ui.enabled_action(
                    !self.batch.running() && self.draft != self.saved,
                    "Save profiles",
                ) {
                    match self.draft.save(root, &self.saved) {
                        Ok(()) => {
                            self.saved = self.draft.clone();
                            self.notice = "Profiles saved".into()
                        }
                        Err(e) => self.notice = e,
                    }
                }
            });
            if self.draft != self.saved {
                ui.weak("Unsaved changes")
            }
            if !self.notice.is_empty() {
                ui.label(&self.notice)
            }
            ui.row(|ui| {
                ui.text(&mut self.new_name, "Profile name");
                let name = self.new_name.trim().to_string();
                let available = !name.is_empty() && !self.draft.profiles.contains_key(&name);
                let add = ui.enabled_action(available, "Create");
                let copy = ui.enabled_action(available && !self.name.is_empty(), "Duplicate");
                if add || copy {
                    let p = if copy {
                        self.draft.profiles[&self.name].clone()
                    } else {
                        Profile {
                            phases: vec![Phase::Autonomous, Phase::Driver],
                            nodes: vec![],
                        }
                    };
                    self.draft.profiles.insert(name.clone(), p);
                    self.name = name;
                    self.new_name.clear();
                    self.selected.clear();
                    self.wire = None;
                }
            });
            for name in self.draft.profiles.keys() {
                ui.row(|ui| {
                    if ui.choice(&mut self.name, name.clone(), name) {
                        self.selected.clear();
                        self.wire = None;
                    }
                    let assigned = self
                        .draft
                        .routes
                        .get(route)
                        .is_some_and(|v| v.contains(name));
                    if ui.action(true, assigned, if assigned { "Assigned" } else { "Assign" }) {
                        let v = self.draft.routes.entry(route.into()).or_default();
                        if assigned {
                            v.retain(|k| k != name)
                        } else {
                            v.push(name.clone())
                        }
                    }
                });
            }
            if self.name.is_empty() {
                return;
            }
            if ui.button("Remove profile") {
                self.draft.profiles.remove(&self.name);
                for names in self.draft.routes.values_mut() {
                    names.retain(|k| k != &self.name)
                }
                self.name.clear();
                self.wire = None;
                return;
            }
            ui.scope(self.name.clone(), |ui| self.graph(ui));
            if let Err(e) = self.draft.validate() {
                ui.colored_label(ui.p.danger, e)
            }
        });
    }
    fn monitor(&mut self, ui: &mut Form, capture: Option<&Path>) {
        let path = capture.map(Trace::path);
        if self.trace != path {
            self.trace = path;
            self.report = Report::default();
            self.length = 0;
            self.last = None
        }
        if let Some(path) = self.trace.as_ref().filter(|_| {
            self.last
                .is_none_or(|t| t.elapsed() >= Duration::from_millis(200))
        }) {
            self.last = Some(Instant::now());
            if let Some(meta) = path.metadata().ok().filter(|m| m.len() != self.length) {
                if let Ok(report) = Report::read(path) {
                    self.report = report;
                    self.length = meta.len();
                }
            }
        }
        if self.length > 0 {
            ui.strong(format!(
                "{} releases · {} contacts · {} captures · {} failures",
                self.report.releases,
                self.report.contacts,
                self.report.captures,
                self.report.failures.len()
            ));
            for e in self.report.events.iter().rev().take(4) {
                ui.colored_label(
                    if e.kind == "failure" {
                        ui.p.danger
                    } else {
                        ui.p.text
                    },
                    format!("{:.2}s · {} {} · {}", e.time_s, e.node, e.kind, e.detail),
                );
            }
        }
    }
}
