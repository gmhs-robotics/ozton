mod recordings;
mod view;

use std::{path::PathBuf, sync::mpsc};

use ozton_analysis::calibration::SessionFit;
use ozton_workspace::calibration::fit_sessions;

#[derive(Default)]
pub(crate) struct Workspace {
    pub(crate) fit: SessionFit,
    pub(crate) job: Option<mpsc::Receiver<SessionFit>>,
}

impl Workspace {
    pub(crate) fn poll(&mut self) {
        let Some(job) = &self.job else { return };
        match job.try_recv() {
            Ok(fit) => self.fit = fit,
            Err(mpsc::TryRecvError::Disconnected) => {
                self.fit.issues.push("Calibration worker stopped".into())
            }
            Err(mpsc::TryRecvError::Empty) => return,
        }
        self.job = None;
    }
}

impl crate::App {
    pub(crate) fn fit_calibration(&mut self, paths: Vec<PathBuf>) -> bool {
        let Some(root) = self.root().map(PathBuf::from) else {
            return false;
        };
        if self.calibration.job.is_some() {
            return false;
        }
        let current = self
            .project
            .as_ref()
            .and_then(|project| project.calibration.clone())
            .unwrap_or_default();
        let (sender, receiver) = mpsc::channel();
        self.calibration.fit = SessionFit {
            sessions: paths.clone(),
            ..Default::default()
        };
        self.calibration.job = Some(receiver);
        std::thread::spawn(move || {
            if sender.send(fit_sessions(&paths, &root, &current)).is_err() {
                crate::app::journal::event(
                    "INFO",
                    "calibration",
                    "Project closed during calibration",
                );
            }
        });
        true
    }

    fn select_calibration_sessions(&mut self, sessions: Vec<PathBuf>) {
        if self.calibration.job.is_none() {
            self.calibration.fit = SessionFit {
                sessions,
                routes: std::mem::take(&mut self.calibration.fit.routes),
                ..Default::default()
            };
        }
    }

    fn import_calibration(&mut self) {
        let Some(root) = self.root().map(PathBuf::from) else {
            return;
        };
        if let Some(paths) = rfd::FileDialog::new()
            .set_directory(crate::project::runs_dir(root.as_ref()))
            .add_filter("OZLOG recordings", &["log", "ozlog"])
            .pick_files()
        {
            let mut selected = self.calibration.fit.sessions.clone();
            for path in paths {
                if !selected.contains(&path) {
                    selected.push(path);
                }
            }
            self.select_calibration_sessions(selected);
        }
    }

    pub(crate) fn stage_calibration(&mut self) {
        let Some(report) = &self.calibration.fit.report else {
            return;
        };
        let Some(project) = self.project.as_mut() else {
            return;
        };
        let proposal = match report.proposal(project.calibration.as_ref()) {
            Ok(proposal) => proposal,
            Err(error) => {
                self.fail(error);
                return;
            }
        };
        if proposal.changes.is_empty() {
            return;
        }
        if let Some(robot) = self.description.draft() {
            if let Err(error) = proposal.profile.check_hardware(robot) {
                self.fail(error);
                return;
            }
        }
        project.calibration = Some(proposal.profile);
        self.dirty = true;
        self.succeed(
            "Calibration staged. Save Project to use it on the next build and simulation.",
        );
    }
}
