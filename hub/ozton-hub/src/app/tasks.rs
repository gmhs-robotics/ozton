//! Background recording jobs and their progress in the desktop workspace.
mod blender;
mod export {
    use std::path::PathBuf;

    use super::{blender::Export, Job};
    use crate::{workspaces::field::Source, App};

    impl App {
        pub(crate) fn open_export(&mut self, id: u64) {
            if self.recordings.busy() {
                return self.fail("Wait for the current recording task to finish");
            }
            let Some(tab) = self.field.tabs.iter().find(|tab| tab.id == id) else {
                return;
            };
            if tab.is_loading() {
                return self.fail("Wait for the recording to finish loading");
            }
            let export = match Export::snapshot(tab, self.prefs.world) {
                Ok(export) => export,
                Err(error) => return self.fail(error),
            };
            let suggested = match &tab.source {
                Source::Replay { run, .. } => run.path.with_extension("blend"),
                _ => PathBuf::from("recording.blend"),
            };
            let Some(mut path) = rfd::FileDialog::new()
                .set_title("Save Blender scene and render MP4")
                .set_file_name(suggested.file_name().unwrap_or_default().to_string_lossy())
                .add_filter("Blender Scene", &["blend"])
                .save_file()
            else {
                return;
            };
            if path.extension().is_none() {
                path.set_extension("blend");
            }
            self.recordings.start(Job::Blender(Box::new(export), path));
        }
    }
}
pub(crate) mod stream;

use std::{
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
};

use ozton_analysis::{pose_comparison, recording_timing};
use ozton_workspace::{analysis, log, project};
use serde_json::{json, Value};
pub(crate) use stream::{StreamPoll, StreamingRun};

use crate::{shell::Page, workspaces::field::Source, write_json, App};

#[derive(Clone)]
pub(crate) struct RunEntry {
    pub path: PathBuf,
    pub bytes: u64,
    pub routes: Option<String>,
    pub modified_unix_ms: Option<u64>,
    pub display: (String, &'static str),
}

pub struct Loaded {
    pub path: PathBuf,
    pub sessions: Vec<Arc<log::Session>>,
    pub overview: Option<Arc<log::Session>>,
    pub reports: Vec<Arc<Value>>,
    pub pose_sources: Vec<Vec<String>>,
    pub stream_timing: Vec<Vec<(String, recording_timing::StreamTiming)>>,
}

impl Loaded {
    pub(crate) fn placeholder(path: PathBuf) -> Self {
        Self::from_partial(path, vec![log::Session::default()])
    }

    fn playback(sessions: Vec<log::Session>) -> (Vec<log::Session>, Option<Arc<log::Session>>) {
        let Some(overview) = log::Session::timeline(&sessions) else {
            return (sessions, None);
        };
        let mut groups: Vec<Vec<log::Session>> = Vec::new();
        let mut indices = std::collections::BTreeMap::new();
        for source in sessions {
            let key = source.input.as_ref().map(|info| info.id.clone());
            let index = *indices.entry(key).or_insert_with(|| {
                groups.push(Vec::new());
                groups.len() - 1
            });
            groups[index].push(source);
        }
        let mut inputs = Vec::with_capacity(groups.len());
        for group in groups {
            if group.len() > 1 {
                if let Some(mut combined) = log::Session::timeline(&group) {
                    combined.input = group.first().and_then(|source| source.input.clone());
                    if let Some(info) = combined.input.as_mut() {
                        info.clock = Some(ozton_analysis::synchronized::ClockMap::identity());
                        info.segments.clear();
                        info.streams = combined
                            .rows
                            .iter()
                            .map(|row| (row.stream_id, row.stream_id))
                            .collect();
                    }
                    inputs.push(combined);
                    continue;
                }
            }
            inputs.extend(group);
        }
        (inputs, Some(Arc::new(overview)))
    }

    pub(crate) fn from_partial(path: PathBuf, sessions: Vec<log::Session>) -> Self {
        let (sessions, overview) = Self::playback(sessions);
        let count = sessions.len();
        Self {
            path,
            overview,
            sessions: sessions.into_iter().map(Arc::new).collect(),
            reports: (0..count).map(|_| Arc::new(Value::Null)).collect(),
            pose_sources: vec![Vec::new(); count],
            stream_timing: (0..count).map(|_| Vec::new()).collect(),
        }
    }

    pub(crate) fn from_complete(
        path: PathBuf,
        sessions: Vec<log::Session>,
    ) -> Result<Self, crate::HubError> {
        if sessions.iter().all(|session| session.rows.is_empty()) {
            return Err(format!("{}: No complete records found", path.display()).into());
        }
        let (sessions, overview) = Self::playback(sessions);
        let reports = sessions
            .iter()
            .map(|session| Arc::new(analysis::summary(session)))
            .collect();
        let pose_sources = sessions.iter().map(pose_comparison::sources).collect();
        let stream_timing = sessions
            .iter()
            .map(|session| {
                recording_timing::streams(session)
                    .map(|(name, timing)| (name.to_owned(), timing))
                    .collect()
            })
            .collect();
        let sessions = sessions.into_iter().map(Arc::new).collect();
        Ok(Self {
            path,
            sessions,
            overview,
            reports,
            pose_sources,
            stream_timing,
        })
    }

    fn read(path: PathBuf) -> Result<Self, crate::HubError> {
        let sessions = log::read(&path).map_err(|error| format!("{}: {error}", path.display()))?;
        Self::from_complete(path, sessions)
    }
}

enum Job {
    Blender(Box<blender::Export>, PathBuf),
    Compare(Vec<PathBuf>),
    Import(PathBuf, Vec<PathBuf>),
    ImportSd {
        root: PathBuf,
        card: PathBuf,
        commit: String,
    },
}

enum Completed {
    Exported(String),
    Compared(Value),
    Imported { count: usize, errors: Vec<String> },
    ImportedSd(project::SdImport),
}

enum Message {
    Progress(usize),
    Done(Result<Completed, crate::HubError>),
}

struct Active {
    receiver: mpsc::Receiver<Message>,
    label: &'static str,
    total: Option<usize>,
    completed: usize,
}

#[derive(Default)]
pub struct Runs {
    pub(crate) sd_card: Option<PathBuf>,
    pub comparison: Option<Value>,
    pub show_comparison: bool,
    active: Option<Active>,
    routes: Option<mpsc::Receiver<(PathBuf, String)>>,
}

impl Runs {
    pub fn busy(&self) -> bool {
        self.active.is_some()
    }

    pub fn progress(&self) -> Option<(&'static str, Option<f32>)> {
        let job = self.active.as_ref()?;
        Some((
            job.label,
            job.total.map(|total| job.completed as f32 / total as f32),
        ))
    }

    fn start(&mut self, job: Job) {
        if self.busy() {
            return;
        }
        let (label, total) = match &job {
            Job::Blender(..) => ("Exporting to Blender", None),
            Job::Compare(paths) => ("Comparing recordings", Some(paths.len())),
            Job::ImportSd { .. } => ("Importing SD runs", None),
            Job::Import(_, paths) if paths.is_empty() => return,
            Job::Import(_, paths) => ("Importing recordings", Some(paths.len())),
        };
        let (sender, receiver) = mpsc::channel();
        self.active = Some(Active {
            receiver,
            label,
            total,
            completed: 0,
        });
        std::thread::spawn(move || {
            let result = job.run(|done| {
                let _ = sender.send(Message::Progress(done));
            });
            let _ = sender.send(Message::Done(result));
        });
    }

    fn poll(&mut self) -> Option<Result<Completed, crate::HubError>> {
        let active = self.active.as_mut()?;
        let outcome = loop {
            match active.receiver.try_recv() {
                Ok(Message::Progress(count)) => active.completed = count,
                Ok(Message::Done(result)) => break result,
                Err(mpsc::TryRecvError::Empty) => return None,
                Err(mpsc::TryRecvError::Disconnected) => {
                    break Err("Recording worker stopped".into());
                }
            }
        };
        self.active = None;
        Some(outcome)
    }
}

impl Job {
    fn run(self, progress: impl Fn(usize)) -> Result<Completed, crate::HubError> {
        match self {
            Self::Blender(export, path) => export.save(&path).map(Completed::Exported),
            Self::Compare(paths) => {
                let mut runs = Vec::with_capacity(paths.len());
                for (index, path) in paths.into_iter().enumerate() {
                    let run = Loaded::read(path)?;
                    runs.push(json!({"path": run.path, "sessions": run.reports}));
                    progress(index + 1);
                }
                Ok(Completed::Compared(json!({
                    "schema_version": 1, "runs": runs,
                    "warning": "Compare equivalent trials; estimated pose is not ground truth."
                })))
            }
            Self::ImportSd { root, card, commit } => project::import_sd_runs(&root, &card, &commit)
                .map(Completed::ImportedSd)
                .map_err(|error| format!("{}: {error}", card.display()).into()),
            Self::Import(root, paths) => {
                let mut count = 0;
                let mut errors = Vec::new();
                for (index, path) in paths.into_iter().enumerate() {
                    match project::import(&root, &path) {
                        Ok(_) => count += 1,
                        Err(error) => errors.push(format!("{}: {error}", path.display())),
                    }
                    progress(index + 1);
                }
                Ok(Completed::Imported { count, errors })
            }
        }
    }
}

impl App {
    pub(crate) fn refresh_runs(&mut self) {
        let previous = std::mem::take(&mut self.runs);
        self.runs = self
            .root()
            .and_then(|root| {
                let root = root.canonicalize().ok()?;
                let runs = crate::project::runs_dir(root.as_ref())
                    .canonicalize()
                    .ok()?;
                (runs != root && runs.starts_with(root)).then_some(runs)
            })
            .and_then(|runs| project::run_files(&runs, false).ok())
            .into_iter()
            .flatten()
            .filter_map(|entry| {
                let path = entry.path();
                if !path
                    .extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("log"))
                {
                    return None;
                }
                let metadata = entry.metadata().ok()?;
                if !metadata.is_file() {
                    return None;
                }
                let modified_unix_ms = metadata
                    .modified()
                    .ok()
                    .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                    .map(|d| d.as_millis() as u64);
                let cached = previous
                    .binary_search_by(|entry| entry.path.cmp(&path))
                    .ok()
                    .and_then(|index| previous.get(index))
                    .filter(|entry| {
                        entry.modified_unix_ms == modified_unix_ms && entry.bytes == metadata.len()
                    });
                let display = cached
                    .map(|entry| entry.display.clone())
                    .unwrap_or_else(|| {
                        crate::workspaces::runs::library_display_name(&path, modified_unix_ms)
                    });
                Some(RunEntry {
                    routes: cached.and_then(|entry| entry.routes.clone()),
                    display,
                    path,
                    bytes: metadata.len(),
                    modified_unix_ms,
                })
            })
            .collect();
        self.runs.sort_by(|a, b| a.path.cmp(&b.path));
        let pending: Vec<_> = self
            .runs
            .iter()
            .filter(|entry| entry.routes.is_none() && !self.field.capture_busy(&entry.path))
            .map(|entry| entry.path.clone())
            .collect();
        self.recordings.routes = None;
        if !pending.is_empty() {
            let (sender, receiver) = mpsc::channel();
            self.recordings.routes = Some(receiver);
            std::thread::spawn(move || {
                for path in pending {
                    let names = log::recorded_routes(&path).unwrap_or_else(|error| {
                        crate::app::journal::event(
                            "WARN",
                            "recordings",
                            format!("{} · {error}", path.display()),
                        );
                        String::new()
                    });
                    if sender.send((path, names)).is_err() {
                        break;
                    }
                }
            });
        }
    }

    pub(crate) fn load_run(&mut self, path: PathBuf) {
        self.start_streaming_run(path, false);
    }

    fn start_recording_tab(&mut self, path: PathBuf, autoplay: bool) -> Result<u64, String> {
        let path = path.canonicalize().unwrap_or(path);
        if self.field.capture_busy(&path) {
            return Err(format!(
                "{}: Pause recording and wait for saving to finish before opening it",
                crate::workspaces::field::file_label(&path)
            ));
        }
        let placeholder = Arc::new(Loaded::placeholder(path.clone()));
        let loader = StreamingRun::start(path, autoplay);
        let id = self.field.add(Source::Replay {
            run: placeholder,
            index: 0,
            loader: Some(loader),
        });
        if let Some(tab) = self.field.tab_mut(id) {
            tab.data = tab
                .telemetry()
                .map(crate::workspaces::field::Data::Telemetry);
        }
        self.page = Page::Field;
        Ok(id)
    }

    pub(crate) fn start_streaming_run(&mut self, path: PathBuf, autoplay: bool) -> bool {
        match self.start_recording_tab(path, autoplay) {
            Ok(_) => true,
            Err(error) => {
                self.fail(error);
                false
            }
        }
    }

    pub(crate) fn open_recordings(
        &mut self,
        paths: Vec<PathBuf>,
        mut failures: Vec<String>,
    ) -> usize {
        if paths.is_empty() && failures.is_empty() {
            return 0;
        }
        if failures.is_empty() && paths.len() == 1 {
            return paths
                .into_iter()
                .next()
                .map_or(0, |path| usize::from(self.start_streaming_run(path, false)));
        }
        let total = paths.len() + failures.len();
        let mut pending = std::collections::BTreeSet::new();
        for path in paths {
            match self.start_recording_tab(path, false) {
                Ok(id) => {
                    pending.insert(id);
                }
                Err(error) => failures.push(error),
            }
        }
        let opened = pending.len();
        if !pending.is_empty() {
            self.field
                .register_recording_batch(total, pending, failures);
        } else if let Err(error) =
            crate::workspaces::field::format_batch_summary(0, total, &failures)
        {
            self.fail(error);
        }
        opened
    }

    pub(crate) fn run_recording(&mut self) {
        if let Some((run, index)) = self.field.recording() {
            let duration = run.sessions.get(index).map_or(0.0, |s| s.duration);
            if let Some(id) = self.field.last_replay {
                self.field.focus(id);
                if let Some(tab) = self.field.tab_mut(id) {
                    if duration > 0.0 {
                        tab.replay.play(duration);
                    } else if let Source::Replay {
                        loader: Some(stream),
                        ..
                    } = &mut tab.source
                    {
                        stream.autoplay = true;
                    }
                    self.page = Page::Field;
                }
            }
        }
    }

    pub(crate) fn compare_recordings(&mut self, paths: Vec<PathBuf>) {
        if paths.len() < 2 {
            self.fail("Select at least two recordings for comparison");
        } else if !self.recordings.busy() {
            self.recordings.start(Job::Compare(paths));
        }
    }

    pub(crate) fn import_recordings(&mut self, paths: Vec<PathBuf>) -> bool {
        if self.recordings.busy() {
            return false;
        }
        let Some(root) = self.root().map(Path::to_path_buf) else {
            return false;
        };
        self.recordings.start(Job::Import(root, paths));
        true
    }

    pub(crate) fn can_import_sd(&self) -> bool {
        self.project.is_some()
            && !self.recordings.busy()
            && !self.loading_project()
            && self.transition.is_none()
    }

    pub(crate) fn import_sd_runs(&mut self, commit: String) {
        if !self.can_import_sd() {
            return;
        }
        if let (Some(root), Some(card)) = (self.root(), &self.recordings.sd_card) {
            self.recordings.start(Job::ImportSd {
                root: root.to_owned(),
                card: card.clone(),
                commit,
            });
        }
    }

    fn open_imported_sd_runs(&mut self, result: project::SdImport) {
        if result.paths.is_empty() && result.errors.is_empty() {
            self.notify("No SD recordings match this commit");
            return;
        }
        self.refresh_runs();
        let mut existing = None;
        let paths: Vec<_> = result
            .paths
            .into_iter()
            .filter_map(|path| {
                let path = path.canonicalize().unwrap_or(path);
                if let Some(tab) = self.field.tabs.iter().find(
                    |tab| matches!(&tab.source, Source::Replay { run, .. } if run.path == path),
                ) {
                    existing = Some(tab.id);
                    None
                } else {
                    Some(path)
                }
            })
            .collect();
        if paths.is_empty() {
            if let Some(id) = existing {
                self.field.focus(id);
                self.page = Page::Field;
            }
            if !result.errors.is_empty() {
                self.fail(result.errors.join("\n"));
            }
        } else {
            self.open_recordings(paths, result.errors);
        }
    }

    pub(crate) fn export_report(&mut self) {
        if self.field.recording_loading() {
            return self.fail("Wait for the recording to finish loading");
        }
        let Some((run, _)) = self.field.recording() else {
            return;
        };
        self.export_recording_report(&Arc::clone(run));
    }

    pub(crate) fn export_recording_report(&mut self, run: &Loaded) {
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name("run-report.json")
            .add_filter("JSON", &["json"])
            .save_file()
        {
            let report = json!({"schema_version": 1, "path": run.path, "sessions": run.reports});
            match write_json(&path, &report) {
                Ok(()) => self.succeed("Report exported"),
                Err(error) => self.fail(error),
            }
        }
    }

    fn task_error(&mut self, source: &str, message: String) {
        let output = &self.terminal;
        let visible = output.open
            && !output.shell_active
            && output.follow_tail
            && output.filter.trim().is_empty();
        self.feedback.task_error(source, message, visible);
    }

    pub(crate) fn poll(&mut self, dt: f64) {
        self.geometry_cache.poll(&mut self.feedback);
        self.poll_project_load();
        self.calibration.poll();
        if let Some(routes) = &self.recordings.routes {
            for (path, names) in routes.try_iter() {
                if let Ok(index) = self.runs.binary_search_by(|entry| entry.path.cmp(&path)) {
                    self.runs[index].routes = Some(names);
                }
            }
        }
        let v5_paused =
            self.deployment.reserves_serial() || self.field.usb_active() || self.terminal.busy();
        self.v5.poll(v5_paused, self.page == Page::Deploy);
        let root = self.root().map(Path::to_path_buf);
        if let Some(root) = root.as_deref() {
            self.behaviors.load_once(root);
        }
        let notices = self.field.poll(root.as_deref(), dt, self.behaviors.draft());
        if !notices.is_empty() {
            self.refresh_runs();
        }
        for result in notices {
            match result {
                Ok(message) => self.succeed(message),
                Err(error) => {
                    if self.draining {
                        self.transition = None;
                        self.draining = false;
                    }
                    self.task_error("field", error.to_string());
                }
            }
        }
        for result in self.field.take_recording_batch_notices() {
            match result {
                Ok(message) => self.succeed(message),
                Err(error) => self.fail(error),
            }
        }
        if !self.finish_transition() && !self.loading_project() {
            let paths: Vec<_> = self.field.pending_recordings.drain(..).collect();
            if !paths.is_empty() {
                self.open_recordings(paths, Vec::new());
            }
        }
        if let Some(result) = self.recordings.poll() {
            match result {
                Ok(Completed::Exported(message)) => self.succeed(message),
                Ok(Completed::Compared(report)) => {
                    self.recordings.comparison = Some(report);
                    self.recordings.show_comparison = true;
                    self.page = Page::Field;
                    self.field.select_inspector(3);
                    self.succeed("Comparison ready");
                }
                Ok(Completed::ImportedSd(result)) => self.open_imported_sd_runs(result),
                Ok(Completed::Imported { count, errors }) => {
                    self.refresh_runs();
                    if count != 0 {
                        self.succeed(format!("Imported {count} recording(s)"));
                    }
                    if !errors.is_empty() {
                        self.fail(errors.join("\n"));
                    }
                }
                Err(error) => self.fail(error),
            }
        }
        if let Some(result) = self.deployment.poll() {
            self.v5.trigger_refresh();
            match result {
                Ok((message, capture)) => {
                    self.succeed(message);
                    if let Some(port) = capture {
                        let mut live = crate::app::live::Live::default();
                        live.autoconnect(port);
                        self.field.add(Source::Usb(live));
                        self.page = Page::Field;
                    }
                }
                Err((source, error)) => self.task_error(source, error),
            }
        }
    }
}
