use std::path::{Path, PathBuf};

use super::{phone::Reference, CalibrationMethod, Dataset, Report, Run, DEFAULT_METHODS};
use crate::log::{self, Session};

impl Run {
    pub(super) fn recording(path: &Path) -> Result<(Session, [u8; 32]), String> {
        let (mut sessions, digest) = Self::inputs(path)?;
        if sessions.len() == 1 {
            return Ok((sessions.pop().ok_or("Empty recording")?, digest));
        }
        Ok((
            Session::timeline(&sessions).ok_or("Unaligned session inputs")?,
            digest,
        ))
    }

    fn inputs(path: &Path) -> Result<(Vec<Session>, [u8; 32]), String> {
        use sha2::{Digest, Sha256};
        struct Recording {
            file: std::fs::File,
            digest: Sha256,
        }
        impl std::io::Read for Recording {
            fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
                let n = self.file.read(buf)?;
                self.digest.update(&buf[..n]);
                Ok(n)
            }
        }
        let file = std::fs::File::open(path).map_err(|e| e.to_string())?;
        let mut input = Recording {
            file,
            digest: Sha256::new(),
        };
        let sessions =
            log::parse(std::io::BufReader::new(&mut input)).map_err(|e| e.to_string())?;
        if sessions.is_empty() {
            return Err("Empty recording".into());
        }
        Ok((sessions, input.digest.finalize().into()))
    }
}

#[derive(Default)]
pub struct SessionFit {
    pub report: Option<Report>,
    pub baseline: Option<PathBuf>,
    pub issues: Vec<String>,
    pub sessions: Vec<PathBuf>,
    pub routes: std::collections::BTreeMap<PathBuf, String>,
}

pub fn fit_sessions(
    paths: &[PathBuf],
    root: &Path,
    current: &ozton_robot::calibration::Calibration,
) -> SessionFit {
    fit_sessions_with_methods(paths, root, current, DEFAULT_METHODS)
}

pub fn fit_sessions_with_methods(
    paths: &[PathBuf],
    root: &Path,
    current: &ozton_robot::calibration::Calibration,
    methods: &[CalibrationMethod],
) -> SessionFit {
    fit(
        paths,
        root,
        current,
        methods,
        None::<fn(&[Run]) -> Result<PathBuf, String>>,
    )
}

/// Parse physical and camera recordings, then fit against a generated full-run baseline.
pub fn fit_recordings(
    paths: &[PathBuf],
    root: &Path,
    current: &ozton_robot::calibration::Calibration,
    simulate: impl FnOnce(&[Run]) -> Result<PathBuf, String>,
) -> SessionFit {
    fit(paths, root, current, DEFAULT_METHODS, Some(simulate))
}

fn fit(
    paths: &[PathBuf],
    root: &Path,
    current: &ozton_robot::calibration::Calibration,
    methods: &[CalibrationMethod],
    simulate: Option<impl FnOnce(&[Run]) -> Result<PathBuf, String>>,
) -> SessionFit {
    let mut result = SessionFit::default();
    let mut dataset = Dataset::with_methods(methods);
    let mut recordings = Vec::new();
    let mut digests = std::collections::BTreeSet::new();
    for path in paths {
        let (inputs, digest) = match Run::inputs(path) {
            Ok(value) => value,
            Err(error) => {
                result.issues.push(format!("{} · {error}", path.display()));
                continue;
            }
        };
        if !digests.insert(digest) {
            result
                .issues
                .push(format!("{} · Duplicate session", path.display()));
            continue;
        }
        let mut names = Vec::new();
        for row in inputs.iter().flat_map(|input| &input.rows) {
            crate::route::collect_name(row, &mut names);
        }
        if !names.is_empty() {
            result.routes.insert(path.clone(), names.join(", "));
        }
        let mut robot = None;
        for (index, source) in inputs.iter().enumerate() {
            if !source
                .rows
                .iter()
                .any(|r| matches!(r.pose_role(), Some("robot" | "truth")))
            {
                continue;
            }
            match Run::from_session(path, source.clone(), digest).and_then(|run| {
                if simulate.is_some() && run.simulation {
                    return Err("Select physical robot and camera recordings. Hub generates the simulation baseline.".into());
                }
                dataset.add(run)
            }) {
                Ok(()) => robot = Some((dataset.runs.len() - 1, index)),
                Err(error) => result.issues.push(format!("{} · {error}", path.display())),
            }
        }
        result.sessions.push(path.clone());
        recordings.push((path, inputs, robot));
    }
    for (path, inputs, owner) in &recordings {
        for camera in inputs
            .iter()
            .filter(|s| s.rows.iter().any(|r| r.pose_role() == Some("camera")))
        {
            let mut matches = Vec::new();
            let mut reason = String::from("No compatible robot session");
            for (_, sources, source) in &recordings {
                let Some((index, input)) = *source else {
                    continue;
                };
                if owner.is_some() && owner != source {
                    continue;
                }
                let run = &dataset.runs[index];
                if run.simulation {
                    continue;
                }
                match Reference::align(run, &sources[input], camera, path) {
                    Ok(track) => matches.push((index, track)),
                    Err(error) => reason = error,
                }
            }
            match matches.len() {
                1 => {
                    if let Some((index, track)) = matches.pop() {
                        dataset.runs[index].references.push(track);
                    }
                }
                0 if dataset.runs.iter().any(|run| !run.simulation) => {
                    result.issues.push(format!("{} · {reason}", path.display()))
                }
                0 => {}
                _ => result.issues.push(format!(
                    "{} · Ambiguous motion across sessions. Excluded from fit.",
                    path.display()
                )),
            }
        }
    }
    if let Some(simulate) = simulate {
        if dataset.runs.is_empty() {
            result
                .issues
                .push("Include a physical robot recording with timed motion data.".into());
        } else {
            let baseline = simulate(&dataset.runs).and_then(|path| {
                let run = Run::read(&path)?;
                if !run.simulation {
                    return Err("Generated baseline has no simulation provenance.".into());
                }
                dataset.add(run)?;
                Ok(path)
            });
            match baseline {
                Ok(path) => result.baseline = Some(path),
                Err(error) => result.issues.push(format!("Simulation baseline · {error}")),
            }
        }
    }
    for run in &dataset.runs {
        if let Some(reason) = &run.interrupted {
            result.issues.push(format!(
                "{} · Using {:.2} s of recorded motion ({reason}).",
                run.path.display(),
                run.duration
            ));
        }
        if run.damaged {
            result.issues.push(format!(
                "{} · Using decoded frames only. Recording contains missing or corrupt data.",
                run.path.display()
            ));
        }
    }
    let mut comparisons = super::comparison::session_errors(&dataset.runs);
    if dataset
        .runs
        .iter()
        .any(|a| dataset.runs.iter().any(|b| !a.same_trajectory(b)))
    {
        comparisons.push("Device fits include different revisions or starting poses. Trajectory comparisons use matching pairs only.".into());
    }
    // Independent pose sessions can be compared even without firmware route events.
    for (i, (path, inputs, owner)) in recordings.iter().enumerate() {
        for (other, sources, other_owner) in recordings.iter().skip(i + 1) {
            if owner.is_some() && other_owner.is_some() {
                continue;
            }
            for left in inputs {
                for right in sources {
                    let (a, b) = if left.duration <= right.duration {
                        (left, right)
                    } else {
                        (right, left)
                    };
                    let label = |path: &Path| {
                        path.file_name()
                            .unwrap_or_default()
                            .to_string_lossy()
                            .into_owned()
                    };
                    let (first, second) = if left.duration <= right.duration {
                        (path, other)
                    } else {
                        (other, path)
                    };
                    match super::alignment::motion(a, b) {
                        Ok(error) => comparisons.push(format!(
                            "{} ↔ {} · {error}",
                            label(first),
                            label(second)
                        )),
                        Err(reason) => {
                            if owner.is_none() && other_owner.is_none() {
                                result.issues.push(format!(
                                    "{} ↔ {} · {reason}",
                                    label(first),
                                    label(second)
                                ));
                            }
                        }
                    }
                }
            }
        }
    }
    let (sim, physical) = dataset.counts();
    let mut report = Report {
        profile: Default::default(),
        sections: Vec::new(),
    };
    if sim > 0 && physical > 0 {
        match dataset.solve_project(root, current) {
            Ok(fit) => report = fit,
            Err(reason) => result.issues.push(reason),
        }
    } else {
        let lines: Vec<_> = dataset
            .runs
            .iter()
            .flat_map(|run| {
                run.references
                    .iter()
                    .map(|reference| reference.summary.clone())
            })
            .collect();
        if !lines.is_empty() {
            report
                .sections
                .push(("Independent observations".into(), lines));
        }
    }
    if !comparisons.is_empty() {
        report
            .sections
            .insert(0, ("Session alignment".into(), comparisons));
    }
    if !report.sections.is_empty() {
        result.report = Some(report);
    }
    result
}
