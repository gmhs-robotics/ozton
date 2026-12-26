//! Background recording jobs and their progress in the desktop workspace.
mod blender;
pub(crate) mod export;

use std::{
    fs,
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
};

use ozton_analysis::{analysis, log, pose_comparison, project, recording_timing};
use serde_json::{json, Value};

use crate::{open_dialog, shell::Page, workspaces::field::Source, write_json, App};

#[derive(Clone)]
pub(crate) struct RunEntry {
    pub path: PathBuf,
    pub bytes: u64,
    pub modified_unix_ms: Option<u64>,
}

pub struct Loaded {
    pub path: PathBuf,
    pub sessions: Vec<Arc<log::Session>>,
    pub reports: Vec<Arc<Value>>,
    pub pose_sources: Vec<Vec<String>>,
    pub stream_timing: Vec<Vec<(String, recording_timing::StreamTiming)>>,
}

impl Loaded {
    fn read(path: PathBuf) -> Result<Self, String> {
        let sessions = log::read(&path).map_err(|error| format!("{}: {error}", path.display()))?;
        if sessions.iter().all(|session| session.rows.is_empty()) {
            return Err(format!("{}: No complete records found", path.display()));
        }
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
            reports,
            pose_sources,
            stream_timing,
        })
    }
}

enum Job {
    Blender(Box<blender::Export>, PathBuf),
    Open(PathBuf, bool),
    Compare(Vec<PathBuf>),
    Import(PathBuf, Vec<PathBuf>),
}

enum Completed {
    Exported(String),
    Opened(Loaded, bool),
    Compared(Value),
    Imported { count: usize, errors: Vec<String> },
}

enum Message {
    Progress(usize),
    Done(Result<Completed, String>),
}

struct Active {
    receiver: mpsc::Receiver<Message>,
    label: &'static str,
    total: Option<usize>,
    completed: usize,
}

#[derive(Default)]
pub struct Runs {
    pub comparison: Option<Value>,
    pub show_comparison: bool,
    active: Option<Active>,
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
            Job::Open(..) => ("Reading recording", None),
            Job::Compare(paths) => ("Comparing recordings", Some(paths.len())),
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

    fn poll(&mut self) -> Option<Result<Completed, String>> {
        let active = self.active.as_mut()?;
        let outcome = loop {
            match active.receiver.try_recv() {
                Ok(Message::Progress(count)) => active.completed = count,
                Ok(Message::Done(result)) => break result,
                Err(mpsc::TryRecvError::Empty) => return None,
                Err(mpsc::TryRecvError::Disconnected) => {
                    break Err("Recording worker stopped".into())
                }
            }
        };
        self.active = None;
        Some(outcome)
    }
}

impl Job {
    fn run(self, progress: impl Fn(usize)) -> Result<Completed, String> {
        match self {
            Self::Blender(export, path) => export.save(&path).map(Completed::Exported),
            Self::Open(path, autoplay) => {
                Loaded::read(path).map(|run| Completed::Opened(run, autoplay))
            }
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
        self.runs = self
            .root()
            .and_then(|root| fs::read_dir(root.join("runs")).ok())
            .into_iter()
            .flatten()
            .filter_map(Result::ok)
            .filter_map(|entry| {
                let path = entry.path();
                if !path
                    .extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("log"))
                {
                    return None;
                }
                let metadata = fs::metadata(&path).ok()?;
                let modified_unix_ms = metadata
                    .modified()
                    .ok()
                    .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                    .map(|d| d.as_millis() as u64);
                metadata.is_file().then_some(RunEntry {
                    path,
                    bytes: metadata.len(),
                    modified_unix_ms,
                })
            })
            .collect();
        self.runs.sort_by(|a, b| a.path.cmp(&b.path));
    }

    pub(crate) fn load_run(&mut self, path: PathBuf) {
        self.recordings.start(Job::Open(path, false));
    }

    pub(crate) fn open_recording(&mut self) {
        if !self.recordings.busy() {
            if let Some(paths) = rfd::FileDialog::new()
                .add_filter("Ozton logs", &["log"])
                .pick_files()
            {
                self.field.pending_recordings.extend(paths);
            }
        }
    }

    pub(crate) fn run_recording(&mut self) {
        if self.recordings.busy() {
            return;
        }
        if let Some((run, index)) = self.field.recording() {
            let duration = run.sessions[index].duration;
            if let Some(id) = self.field.last_replay {
                self.field.focus(id);
                if let Some(tab) = self.field.tab_mut(id) {
                    tab.replay.play(duration);
                    self.page = Page::Field;
                }
            }
        } else if let Some(path) = open_dialog(&["log"]) {
            self.recordings.start(Job::Open(path, true));
        }
    }

    pub(crate) fn compare_dialog(&mut self) {
        if self.recordings.busy() {
            return;
        }
        if let Some(paths) = rfd::FileDialog::new()
            .add_filter("Ozton logs", &["log"])
            .pick_files()
        {
            if paths.len() < 2 {
                self.fail("Select at least two recordings for comparison");
            } else {
                self.recordings.start(Job::Compare(paths));
            }
        }
    }

    pub(crate) fn import_dialog(&mut self) {
        if self.recordings.busy() {
            return;
        }
        if let Some(root) = self.root().map(Path::to_path_buf) {
            if let Some(paths) = rfd::FileDialog::new()
                .add_filter("Ozton logs", &["log"])
                .pick_files()
            {
                self.recordings.start(Job::Import(root, paths));
                self.page = Page::Runs;
            }
        } else {
            self.open_recording();
        }
    }

    pub(crate) fn export_report(&mut self) {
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
        let v5_paused = self.deployment.busy() || self.field.usb_active() || self.terminal.busy();
        self.v5.poll(v5_paused, self.page == Page::Deploy);
        let root = self.root().map(Path::to_path_buf);
        for result in self.field.poll(root.as_deref(), dt) {
            self.refresh_runs();
            match result {
                Ok(message) => self.succeed(message),
                Err(error) => {
                    if self.draining {
                        self.transition = None;
                        self.draining = false;
                    }
                    self.task_error("field", error);
                }
            }
        }
        if !self.finish_transition() && !self.recordings.busy() {
            if let Some(path) = self.field.pending_recordings.pop_front() {
                self.load_run(path);
            }
        }
        if let Some(result) = self.recordings.poll() {
            match result {
                Ok(Completed::Exported(message)) => self.succeed(message),
                Ok(Completed::Opened(run, autoplay)) => {
                    let duration = run.sessions[0].duration;
                    let id = self.field.add(Source::Replay {
                        run: Arc::new(run),
                        index: 0,
                    });
                    if let Some(tab) = self.field.tab_mut(id) {
                        tab.data = tab
                            .telemetry()
                            .map(crate::workspaces::field::Data::Telemetry);
                        if autoplay {
                            tab.replay.play(duration);
                        }
                    }
                    self.page = Page::Field;
                    self.succeed("Recording loaded");
                }
                Ok(Completed::Compared(report)) => {
                    self.recordings.comparison = Some(report);
                    self.recordings.show_comparison = true;
                    self.page = Page::Field;
                    self.field.select_inspector(3);
                    self.succeed("Comparison ready");
                }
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
                Ok(message) => {
                    self.succeed(message);
                    if self.deployment.take_run_completed() {
                        let mut live = crate::app::live::Live::default();
                        live.autoconnect();
                        self.field.add(Source::Usb(live));
                        self.page = Page::Field;
                    }
                }
                Err((source, error)) => self.task_error(source, error),
            }
        }
    }
}
