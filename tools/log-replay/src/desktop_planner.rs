//! JerryIO-style native field canvas. Geometry is shared with the agent interface.
use std::path::PathBuf;

use ozton_hub::{
    planner::{Plan, Point, Segment, PreparedPath},
    project::Config,
};

mod canvas;
mod inspector;
mod ui;
mod viewport;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Handle {
    Start,
    End(usize),
    Control1(usize),
    Control2(usize),
}
pub struct Planner {
    plan: Plan,
    route: usize,
    selected: Handle,
    path: Option<PathBuf>,
    dirty: bool,
    undo: Vec<Plan>,
    redo: Vec<Plan>,
    drag: bool,
    view: viewport::View,
    cubic: bool,
    show_footprint: bool,
    show_samples: bool,
    show_reference: bool,
    show_measured: bool,
    built_dir: Option<PathBuf>,
    built_paths: Vec<PreparedPath>,
    built_index: usize,
    show_built: bool,
    feet: bool,
    message: String,
    pending_load: Option<PathBuf>,
}
impl Default for Planner {
    fn default() -> Self {
        Self {
            plan: Plan::default(),
            route: 0,
            selected: Handle::Start,
            path: None,
            dirty: false,
            undo: vec![],
            redo: vec![],
            drag: false,
            view: Default::default(),
            cubic: true,
            show_footprint: true,
            show_samples: false,
            show_reference: true,
            show_measured: true,
            built_dir: None,
            built_paths: Vec::new(),
            built_index: 0,
            show_built: true,
            feet: false,
            message: String::new(),
            pending_load: None,
        }
    }
}
impl Planner {
    pub(crate) fn sync_built(&mut self, dir: Option<PathBuf>) {
        if self.built_dir == dir { return; }
        self.built_dir = dir;
        self.built_index = 0;
        self.built_paths.clear();
        if let Some(dir) = &self.built_dir {
            match PreparedPath::read_directory(dir) {
                Ok(paths) => {
                    self.built_paths = paths;
                    self.built_index = self.built_paths.iter().position(|p| p.name == "MATCH_OPENING_CURVE").unwrap_or(0);
                }
                Err(error) => self.message = error,
            }
        }
    }

    pub fn confirming(&self) -> bool {
        self.pending_load.is_some()
    }
    pub fn has_changes(&self) -> bool {
        self.dirty
    }
    fn checkpoint(&mut self) {
        self.undo.push(self.plan.clone());
        if self.undo.len() > 100 {
            self.undo.remove(0);
        }
        self.redo.clear();
        self.dirty = true;
    }
    fn normalize(&mut self) {
        self.route = self.route.min(self.plan.routes.len().saturating_sub(1));
        self.selected = Handle::Start;
    }
    fn undo(&mut self) {
        if let Some(p) = self.undo.pop() {
            self.redo.push(std::mem::replace(&mut self.plan, p));
            self.normalize();
            self.dirty = true;
        }
    }
    fn redo(&mut self) {
        if let Some(p) = self.redo.pop() {
            self.undo.push(std::mem::replace(&mut self.plan, p));
            self.normalize();
            self.dirty = true;
        }
    }
    fn load(&mut self, path: PathBuf) {
        match Plan::load(&path) {
            Ok(plan) => {
                self.plan = plan;
                self.path = Some(path);
                self.undo.clear();
                self.redo.clear();
                self.normalize();
                self.dirty = false;
                self.message = "Plan opened".into();
            }
            Err(e) => self.message = e,
        }
    }
    fn save(&mut self, as_new: bool) {
        let path = if as_new || self.path.is_none() {
            rfd::FileDialog::new()
                .set_file_name("route.plan.json")
                .add_filter("Ozton plan", &["json"])
                .save_file()
        } else {
            self.path.clone()
        };
        if let Some(p) = path {
            match crate::write_json(&p, &self.plan) {
                Ok(()) => {
                    self.path = Some(p);
                    self.dirty = false;
                    self.message = "Plan saved".into();
                }
                Err(e) => self.message = e,
            }
        }
    }
    fn export(&mut self) {
        match self.plan.rust() {
            Ok(code) => {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("planned_paths.rs")
                    .add_filter("Rust", &["rs"])
                    .save_file()
                {
                    match std::fs::write(&p, code) {
                        Ok(()) => self.message = format!("Exported {}", p.display()),
                        Err(e) => self.message = e.to_string(),
                    }
                }
            }
            Err(e) => self.message = e,
        }
    }
    fn point(&self, h: Handle) -> Point {
        let r = &self.plan.routes[self.route];
        match h {
            Handle::Start => r.start,
            Handle::End(i) => r.segments[i].end(),
            Handle::Control1(i) => match r.segments[i] {
                Segment::Cubic { control1, .. } => control1,
                _ => r.start_of(i),
            },
            Handle::Control2(i) => match r.segments[i] {
                Segment::Cubic { control2, .. } => control2,
                _ => r.segments[i].end(),
            },
        }
    }
    fn set_point(&mut self, h: Handle, p: Point) {
        let r = &mut self.plan.routes[self.route];
        match h {
            Handle::Start => r.set_start(p),
            Handle::End(i) => r.set_end(i, p),
            Handle::Control1(i) => {
                if let Segment::Cubic { control1, .. } = &mut r.segments[i] {
                    *control1 = p
                }
            }
            Handle::Control2(i) => {
                if let Segment::Cubic { control2, .. } = &mut r.segments[i] {
                    *control2 = p
                }
            }
        }
    }
    fn handles(&self) -> Vec<Handle> {
        let mut result = vec![Handle::Start];
        for (i, s) in self.plan.routes[self.route].segments.iter().enumerate() {
            if matches!(s, Segment::Cubic { .. }) {
                result.extend([Handle::Control1(i), Handle::Control2(i)]);
            }
            result.push(Handle::End(i));
        }
        result
    }
    pub(crate) fn render(&self, cfg: &Config, assets: Option<&crate::models::Assets>) {
        self.view.render(cfg, assets);
    }
}
