//! Background recording jobs and their progress in the desktop workspace.
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
};

use ozton_analysis::{analysis, log, project};
use serde_json::{json, Value};

use crate::{desktop_shell::Page, open_dialog, write_json, App};

#[derive(Clone)]
pub(crate) struct RunEntry {
    pub path: PathBuf,
    pub bytes: u64,
}

pub struct Loaded {
    pub path: PathBuf,
    pub sessions: Vec<Arc<log::Session>>,
    pub reports: Vec<Value>,
}

impl Loaded {
    fn read(path: PathBuf) -> Result<Self, String> {
        let sessions = log::read(&path).map_err(|error| format!("{}: {error}", path.display()))?;
        if sessions.iter().all(|session| session.rows.is_empty()) {
            return Err(format!("{}: No complete records found", path.display()));
        }
        let reports = sessions.iter().map(analysis::summary).collect();
        let sessions = sessions.into_iter().map(Arc::new).collect();
        Ok(Self {
            path,
            sessions,
            reports,
        })
    }
}

enum Job {
    Open(PathBuf, bool),
    Compare(Vec<PathBuf>),
    Import(PathBuf, Vec<PathBuf>),
}

enum Completed {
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
    pub loaded: Option<Loaded>,
    pub comparison: Option<Value>,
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
                metadata.is_file().then_some(RunEntry {
                    path,
                    bytes: metadata.len(),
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
            if let Some(path) = open_dialog(&["log"]) {
                self.load_run(path);
            }
        }
    }

    pub(crate) fn run_recording(&mut self) {
        if self.recordings.busy() {
            return;
        }
        if let Some(duration) = self.session().map(|session| session.duration) {
            self.replay.play(duration);
            self.field_source = crate::FieldSource::Recording;
            self.page = Page::Field;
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
        let Some(run) = &self.recordings.loaded else {
            return;
        };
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

    pub(crate) fn poll(&mut self) {
        let root = self.root().map(Path::to_path_buf);
        if let Some(result) = self.sim.poll(root.as_deref()) {
            self.refresh_runs();
            match result {
                Ok(message) => self.succeed(message),
                Err(error) => self.fail(error),
            }
        }
        if let Some(result) = self.live.poll(root.as_deref()) {
            self.refresh_runs();
            match result {
                Ok(message) => self.succeed(message),
                Err(error) => self.fail(error),
            }
        }
        if !self.recordings.busy() {
            if let Some(path) = self.live.take_review() {
                self.load_run(path);
            }
        }
        if let Some(result) = self.recordings.poll() {
            match result {
                Ok(Completed::Opened(run, autoplay)) => {
                    self.recordings.loaded = Some(run);
                    self.select_session(0);
                    self.field_source = crate::FieldSource::Recording;
                    self.page = Page::Field;
                    if autoplay {
                        if let Some(duration) = self.session().map(|session| session.duration) {
                            self.replay.play(duration);
                        }
                    }
                    self.succeed("Recording loaded");
                }
                Ok(Completed::Compared(report)) => {
                    self.recordings.comparison = Some(report);
                    self.analysis_tab = 5;
                    self.page = Page::Analysis;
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
            match result {
                Ok(message) => {
                    self.succeed(message);
                    if self.deployment.take_run_completed() {
                        self.field_source = crate::FieldSource::Live;
                        self.page = Page::Field;
                        self.live.autoconnect();
                    }
                }
                Err(error) => self.fail(error),
            }
        }
    }
}
