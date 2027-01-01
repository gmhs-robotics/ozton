//! One project draft shared across the graph workspace and simulation tabs.
mod batch;
mod curve {
    use super::*;
    pub(super) fn edit(
        ui: &mut Form,
        points: &mut Vec<Point>,
        spread: &mut f64,
        preview: &mut preview::Preview,
    ) {
        ui.weak("Release · inward → · free flight until contact");
        ui.row(|ui| {
            ui.choice(&mut preview.drawing, false, "Move points");
            ui.choice(&mut preview.drawing, true, "Draw path");
        });
        ui.weak(if preview.drawing {
            "Draw down from the piece. Each point uses the free-fall time at that height."
        } else {
            "Drag a numbered target. The line shows the fitted drop."
        });
        let end = points.last().map_or(0.2, |p| p.time_s).max(0.2);
        let span = preview.span.max(0.01);
        let [ox, oy] = preview.origin;
        let project = |[x, _, z]: [f64; 3]| [ox + x as f32 / span, oy + z as f32 / span];
        let mut lines = vec![(vec![[ox, oy], [ox, 1.]], ui.p.outline)];
        if let Ok(v) = fit(points) {
            let speed = v.iter().map(|n| n * n).sum::<f64>().sqrt();
            let valid = speed <= 1. && v[2] >= -1e-9;
            lines.push((
                (0..=100)
                    .map(|i| project(trajectory(v, end * i as f64 / 100.)))
                    .collect(),
                if valid { ui.p.accent } else { ui.p.danger },
            ));
            ui.label(format!("Release · {speed:.3} m/s"));
            if !valid {
                ui.colored_label(ui.p.danger, "Use a downward drop at up to 1 m/s.")
            }
        }
        let labels = points
            .iter()
            .enumerate()
            .map(|(i, p)| (project(p.offset_m), (i + 1).to_string(), ui.p.accent))
            .collect();
        if let Some([x, y]) = ui.diagram(&preview.side, 272., lines, labels) {
            let inward = ((x - ox) * span) as f64;
            let down = ((y - oy) * span) as f64;
            if preview.drawing {
                if down >= 0.001 {
                    let t = fall_time(down);
                    if !preview.stroke {
                        points.clear();
                        preview.stroke = true;
                    }
                    let sample = Point {
                        time_s: t,
                        offset_m: [inward, 0., down],
                    };
                    if points.last().is_none_or(|p| t >= p.time_s + 0.025) {
                        points.push(sample);
                    }
                }
            } else {
                let distance = |p: &Point| {
                    let [a, b] = project(p.offset_m);
                    (x - a).hypot(y - b)
                };
                let index = preview.handle.or_else(|| {
                    points
                        .iter()
                        .enumerate()
                        .min_by(|(_, a), (_, b)| distance(a).total_cmp(&distance(b)))
                        .map(|(i, _)| i)
                });
                preview.handle = index;
                if let Some(p) = index.and_then(|i| points.get_mut(i)) {
                    p.offset_m[0] = inward;
                    p.offset_m[2] = down;
                }
            }
        } else {
            preview.stroke = false;
            preview.handle = None;
        }
        let mut remove = None;
        for (i, point) in points.iter_mut().enumerate() {
            ui.scope(i, |ui| {
                ui.row(|ui| {
                    ui.number(&mut point.time_s, Some(0.01..=1.), "s");
                    if ui.button(format!("Remove {}", i + 1)) {
                        remove = Some(i)
                    }
                });
                for (v, unit) in point.offset_m.iter_mut().zip(["Inward", "North", "Down"]) {
                    ui.row(|ui| {
                        ui.number(v, None, "m");
                        ui.label(unit);
                    });
                }
            });
        }
        if let Some(i) = remove {
            points.remove(i);
        }
        let t = points.last().map_or(0.1, |p| p.time_s + 0.05);
        if ui.enabled_action(t <= 1., "Add point") {
            points.push(Point {
                time_s: t,
                offset_m: trajectory(fit(points).unwrap_or([0.; 3]), t),
            });
        }
        ui.row(|ui| {
            ui.number(spread, Some(0.0..=1.), "m/s");
            ui.label("Spread per axis (±)");
        });
    }
}
pub(crate) mod graph;
mod history {
    //! Record one edit per completed gesture. Save points stay independent of undo.
    use super::{Editor, Library};

    #[derive(Default)]
    pub(super) struct History {
        past: Vec<Snapshot>,
        current: Option<Snapshot>,
        future: Vec<Snapshot>,
    }

    struct Snapshot {
        library: Library,
        profile: String,
        selection: String,
    }

    impl Editor {
        pub fn checkpoint(&mut self) {
            if self.view.dragging() {
                return;
            }
            if let Some(current) = &mut self.history.current {
                if current.library == self.draft {
                    current.profile.clone_from(&self.name);
                    current.selection.clone_from(&self.selected);
                    return;
                }
            }
            let next = Snapshot {
                library: self.draft.clone(),
                profile: self.name.clone(),
                selection: self.selected.clone(),
            };
            if let Some(previous) = self.history.current.replace(next) {
                self.history.past.push(previous);
            }
            self.history.future.clear();
        }

        pub fn undo(&mut self) {
            self.step_history(false);
        }

        pub fn redo(&mut self) {
            self.step_history(true);
        }

        fn step_history(&mut self, forward: bool) {
            if self.view.dragging() {
                return;
            }
            self.checkpoint();
            let history = &mut self.history;
            let (from, to) = if forward {
                (&mut history.future, &mut history.past)
            } else {
                (&mut history.past, &mut history.future)
            };
            let Some(next) = from.pop() else { return };
            self.view.cancel();
            if self.name != next.profile {
                self.view = Default::default();
            }
            self.renaming = false;
            self.draft.clone_from(&next.library);
            self.name.clone_from(&next.profile);
            self.selected.clone_from(&next.selection);
            self.preview = Default::default();
            self.notice.clear();
            if let Some(previous) = history.current.replace(next) {
                to.push(previous);
            }
        }
    }
}
mod inspector;
mod order;
mod palette;
mod preview;
mod session {
    use std::time::{Duration, Instant};

    use super::*;

    #[derive(Default)]
    pub(crate) struct Session {
        pub(in crate::sim) last_draft: Option<Library>,
        pub(in crate::sim) warned_legacy_sdk: bool,
        pub(in crate::sim) batch: batch::Sweep,
        trace: Option<PathBuf>,
        pub report: Report,
        last: Option<Instant>,
        length: u64,
        event_end: Option<usize>,
    }
    impl Session {
        pub(crate) fn batch_running(&self) -> bool {
            self.batch.running()
        }

        pub(in crate::sim) fn panel(
            &mut self,
            ui: &mut Form,
            editor: &mut Editor,
            route: &str,
            capture: Option<&Path>,
            editable: bool,
        ) {
            ui.section("Behavior profiles", true, |ui| {
                editor.assignment(ui, route, editable);
                self.monitor(ui, capture);
                if ui.button("Open behavior editor") {
                    editor.route = route.to_owned();
                    editor.open_requested = true;
                }
                if !editor.notice.is_empty() {
                    ui.label(&editor.notice)
                }
            });
        }
        fn monitor(&mut self, ui: &mut Form, capture: Option<&Path>) {
            self.refresh(capture);
            if self.length > 0 {
                ui.strong(format!(
                    "{} releases · {} contacts · {} captures · {} failures",
                    self.report.releases,
                    self.report.contacts,
                    self.report.captures,
                    self.report.failures.len()
                ));
                let events = &self.report.events;
                const PAGE_SIZE: usize = 4;
                // Pin older pages to their event indices as new live events arrive.
                let end = self.event_end.unwrap_or(events.len()).min(events.len());
                let start = end.saturating_sub(PAGE_SIZE);
                for e in events[start..end].iter().rev() {
                    ui.colored_label(
                        if e.kind == "failure" {
                            ui.p.danger
                        } else {
                            ui.p.text
                        },
                        format!("{:.2}s · {} {} · {}", e.time_s, e.node, e.kind, e.detail),
                    );
                }
                if events.len() > PAGE_SIZE {
                    ui.weak(format!("Events {}–{} of {}", start + 1, end, events.len()));
                    ui.row(|ui| {
                        if ui.enabled_action(start > 0, "Older") {
                            self.event_end = Some(start);
                        }
                        if ui.enabled_action(end < events.len(), "Newer") {
                            let next = end + PAGE_SIZE;
                            self.event_end = (next < events.len()).then_some(next);
                        }
                        if self.event_end.is_some() && ui.button("Latest") {
                            self.event_end = None;
                        }
                    });
                }
            }
        }
        pub(crate) fn refresh(&mut self, capture: Option<&Path>) {
            let path = capture.map(Trace::path);
            if self.trace != path {
                self.trace = path;
                self.event_end = None;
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
                        if report.events.len() < self.report.events.len() {
                            self.event_end = None;
                        }
                        self.report = report;
                        self.length = meta.len();
                    }
                }
            }
        }
    }
}
mod spatial;
use ozton_simulator::{behavior::*, field::judging::Phase, FieldSpec};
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
    starts: std::collections::BTreeMap<String, ozton_simulator::spec::StartPoseSpec>,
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
                    self.routes.push("default".into())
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
}

impl Editor {
    pub fn names(&self) -> impl Iterator<Item = &String> {
        self.draft.profiles.keys()
    }
    pub fn new_tab(&mut self, copy: bool) {
        let base = if copy {
            format!("{} copy", self.name)
        } else {
            "Profile".into()
        };
        let name = (1..)
            .map(|i| format!("{base} {i}"))
            .find(|s| !self.draft.profiles.contains_key(s))
            .unwrap();
        let profile = if copy {
            self.draft.profiles[&self.name].clone()
        } else {
            Profile::default()
        };
        self.draft.profiles.insert(name.clone(), profile);
        self.select(name);
        self.begin_rename();
    }
    pub fn begin_rename(&mut self) {
        self.renaming = true;
        self.new_name = self.name.clone();
    }
    pub fn rename_form(&mut self, ui: &mut Form) {
        ui.scope(self.name.clone(), |ui| {
            ui.row(|ui| {
                ui.text(&mut self.new_name, "Profile name");
                let name = self.new_name.trim().to_owned();
                if ui.enabled_action(
                    !name.is_empty()
                        && !name.contains('/')
                        && (!self.draft.profiles.contains_key(&name) || self.name == name),
                    "Done",
                ) {
                    let profile = self.draft.profiles.remove(&self.name).unwrap();
                    self.draft.profiles.insert(name.clone(), profile);
                    for names in self.draft.routes.values_mut() {
                        for n in names.iter_mut().filter(|n| **n == self.name) {
                            *n = name.clone()
                        }
                    }
                    for node in self.draft.profiles.values_mut().flat_map(|p| &mut p.nodes) {
                        if let Op::Group { profile, .. } = &mut node.op {
                            if *profile == self.name {
                                *profile = name.clone()
                            }
                        }
                    }
                    self.name = name;
                    self.renaming = false;
                    self.view.cancel();
                }
                if ui.button("Cancel") {
                    self.renaming = false;
                }
            })
        });
    }
    pub fn delete_tab(&mut self) {
        self.draft.profiles.remove(&self.name);
        for names in self.draft.routes.values_mut() {
            names.retain(|n| n != &self.name)
        }
        self.select(
            self.draft
                .profiles
                .keys()
                .next()
                .cloned()
                .unwrap_or_default(),
        );
    }
    pub fn layout(&self) -> &'static ozton_simulator::games::Layout {
        let game = self.game;
        let start = self
            .starts
            .get(&self.route)
            .and_then(|s| s.field_id.as_deref());
        game.resolve(&self.route, None, start)
            .unwrap_or_else(|_| game.for_route(&self.route))
    }
    pub fn set_field(&mut self, id: &str) {
        if self.field.as_ref().is_none_or(|(old, _)| old != id) {
            self.field = FieldRegistry::resolve(id)
                .ok()
                .map(|(_, spec)| (id.to_owned(), spec));
        }
    }
    pub fn sidebar(&mut self, ui: &mut Form) {
        if !self.notice.is_empty() {
            ui.colored_label(ui.p.danger, &self.notice)
        }
        if self.name.is_empty() {
            return;
        }
        ui.scope(self.name.clone(), |ui| {
            let route = self.route.clone();
            ui.menu(format!("Route · {route}"), |ui| {
                for r in &self.routes {
                    ui.choice(&mut self.route, r.clone(), r);
                }
            });
            let assigned = self.draft.assigned(&self.route).contains(&self.name);
            if ui.action(
                true,
                assigned,
                if assigned {
                    "✓ Assigned to route"
                } else {
                    "Assign to route"
                },
            ) {
                self.assign(&self.name.clone(), &self.route.clone());
            }
            ui.separator();
            if !self.nodes().is_empty() {
                if let Err(e) = self.draft.validate() {
                    ui.colored_label(ui.p.danger, e)
                }
            }
        });
    }
}
