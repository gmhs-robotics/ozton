//! Transient recordings and fit results belong to the open project.
mod pairing;
mod recordings;
mod view;

use std::{path::PathBuf, sync::mpsc};

use ozton_analysis::calibration::{Dataset, Report};
use ozton_robot::calibration::Calibration;

#[derive(Default)]
pub(crate) struct Workspace {
    dataset: Dataset,
    job: Option<mpsc::Receiver<Outcome>>,
    report: Option<Report>,
    issues: Vec<String>,
}

struct Outcome {
    dataset: Dataset,
    report: Option<Report>,
    issues: Vec<String>,
}

impl Workspace {
    fn process(
        &mut self,
        root: PathBuf,
        paths: Vec<PathBuf>,
        phone: Option<(usize, PathBuf)>,
        current: Calibration,
    ) {
        if self.job.is_some() {
            return;
        }
        let mut dataset = std::mem::take(&mut self.dataset);
        self.report = None;
        self.issues.clear();
        let (sender, receiver) = mpsc::channel();
        self.job = Some(receiver);
        std::thread::spawn(move || {
            let mut issues = Vec::new();
            for path in paths {
                if let Err(reason) = dataset.import(&path) {
                    issues.push(format!("{} · {reason}", path.display()));
                }
            }
            if let Some((index, path)) = phone {
                if let Err(e) = dataset.attach_camera(index, &path, None) {
                    issues.push(format!("{} · {e}", path.display()));
                }
            }
            let report = match dataset.counts() {
                (0, _) | (_, 0) => None,
                _ => match dataset.solve_project(&root, &current) {
                    Ok(report) => Some(report),
                    Err(e) => {
                        issues.push(e);
                        None
                    }
                },
            };
            let _ = sender.send(Outcome {
                dataset,
                report,
                issues,
            });
        });
    }

    pub(crate) fn poll(&mut self) {
        let Some(job) = &self.job else {
            return;
        };
        match job.try_recv() {
            Ok(outcome) => {
                self.dataset = outcome.dataset;
                self.report = outcome.report;
                self.issues = outcome.issues;
            }
            Err(mpsc::TryRecvError::Disconnected) => self
                .issues
                .push("Calibration worker stopped. Import the runs again.".into()),
            Err(mpsc::TryRecvError::Empty) => return,
        }
        self.job = None;
    }
}

impl crate::App {
    fn fit_calibration(
        &mut self,
        root: PathBuf,
        paths: Vec<PathBuf>,
        phone: Option<(usize, PathBuf)>,
    ) {
        let current = self
            .project
            .as_ref()
            .and_then(|project| project.calibration.clone())
            .unwrap_or_default();
        self.calibration.process(root, paths, phone, current);
    }

    fn import_calibration(&mut self) {
        let Some(root) = self.root().map(PathBuf::from) else {
            return;
        };
        if let Some(paths) = rfd::FileDialog::new()
            .set_directory(root.join("runs"))
            .add_filter("OZLOG recordings", &["log", "ozlog"])
            .pick_files()
        {
            self.fit_calibration(root, paths, None);
        }
    }

    fn toggle_phone(&mut self, index: usize) {
        let Some(root) = self.root().map(PathBuf::from) else {
            return;
        };
        if self.calibration.dataset.runs()[index]
            .camera_path()
            .is_some()
        {
            self.calibration.dataset.detach_camera(index);
            self.fit_calibration(root, Vec::new(), None);
        } else if let Some(path) = rfd::FileDialog::new()
            .set_title("iPhone robot-tag recording for this run")
            .set_directory(root.join("runs"))
            .add_filter("OZLOG recordings", &["log", "ozlog"])
            .pick_file()
        {
            self.fit_calibration(root, Vec::new(), Some((index, path)));
        }
    }

    fn remove_calibration_run(&mut self, index: usize) {
        if let Some(root) = self.root().map(PathBuf::from) {
            self.calibration.dataset.remove(index);
            self.fit_calibration(root, Vec::new(), None);
        }
    }

    fn stage_calibration(&mut self) {
        let Some(report) = &self.calibration.report else {
            return;
        };
        let Some(project) = self.project.as_mut() else {
            return;
        };
        let mut merged = project.calibration.clone().unwrap_or_default();
        merged.merge(&report.profile);
        if merged == Calibration::default() {
            return;
        }
        if let Some(robot) = self.description.draft() {
            if let Err(error) = merged.check_hardware(robot) {
                self.fail(error);
                return;
            }
        }
        project.calibration = Some(merged);
        self.dirty = true;
        self.succeed(
            "Calibration staged. Save Project to use it on the next build and simulation.",
        );
    }
}
