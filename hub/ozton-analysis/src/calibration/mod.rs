//! Paired autonomous-run identification. Fits consume measured channels only.
mod alignment;
mod comparison;
mod diameter;
mod dynamics;
mod fit;
mod motors;
mod phone;
mod recording;
mod replay;
mod report;
mod run;
mod sensors;
mod smart_port;
mod tracking;

use fit::{error, solve, Sample};
use ozton_robot::{calibration::Calibration, Robot};
use ozton_robot_model::RobotCadBundle;
pub use recording::{fit_sessions, SessionFit};
pub use run::Run;

const MAX_GAP_S: f64 = 0.25;

#[derive(Default)]
pub struct Dataset {
    runs: Vec<Run>,
}

impl Dataset {
    pub fn runs(&self) -> &[Run] {
        &self.runs
    }

    pub fn add(&mut self, run: Run) -> Result<(), String> {
        for previous in &self.runs {
            if previous.path == run.path || previous.fingerprint == run.fingerprint {
                return Err("Recording already included.".into());
            }
            previous.compatible(&run)?;
        }
        self.runs.push(run);
        Ok(())
    }

    pub fn remove(&mut self, index: usize) {
        self.runs.remove(index);
    }

    pub fn counts(&self) -> (usize, usize) {
        let sim = self.runs.iter().filter(|r| r.simulation).count();
        (sim, self.runs.len() - sim)
    }

    pub fn solve(&self, robot: &Robot) -> Result<Report, String> {
        self.solve_with_model(robot, None)
    }

    pub fn solve_project(
        &self,
        root: &std::path::Path,
        current: &Calibration,
    ) -> Result<Report, String> {
        let bundle = RobotCadBundle::load_from_dir(
            &RobotCadBundle::bundle_dir_for_project(root),
            Some(root),
        )
        .map_err(|e| e.to_string())?;
        self.solve_with_model(&bundle.description(), Some((&bundle, current)))
    }

    fn solve_with_model(
        &self,
        robot: &Robot,
        model: Option<(&RobotCadBundle, &Calibration)>,
    ) -> Result<Report, String> {
        robot.validate_model().map_err(|e| e.to_string())?;
        let (sim, mut train): (Vec<_>, Vec<_>) = self.runs.iter().partition(|r| r.simulation);
        if sim.is_empty() || train.is_empty() {
            return Err("Include a simulation and a physical run.".into());
        }
        let test = if train.len() > 1 {
            train.split_off(train.len() - 1)
        } else {
            Vec::new()
        };
        let data = Data { sim, train, test };
        let mut report = data.report(robot);
        if let Some((bundle, current)) = model {
            let mut lines = Vec::new();
            let mut combined = current.clone();
            combined.merge(&report.profile);
            let result = combined
                .check_hardware(robot)
                .map_err(|e| e.to_string())
                .and_then(|()| bundle.compile().map_err(|e| e.to_string()))
                .and_then(|mut spec| {
                    spec.apply_calibration(&combined)
                        .map_err(|e| e.to_string())?;
                    data.dynamics(&spec, &mut lines)
                });
            match result {
                Ok(update) => report.profile.merge(&update),
                Err(reason) => lines.push(format!("Skipped command replay · {reason}")),
            }
            report.sections.push(("Motor command replay".into(), lines));
        }
        report
            .profile
            .check_hardware(robot)
            .map_err(|e| e.to_string())?;
        Ok(report)
    }
}

pub struct Report {
    pub profile: Calibration,
    pub sections: Vec<(String, Vec<String>)>,
}

struct Data<'a> {
    sim: Vec<&'a Run>,
    train: Vec<&'a Run>,
    test: Vec<&'a Run>,
}

impl Data<'_> {
    fn compare<const N: usize>(
        &self,
        sim: &[Sample<N>],
        real: &[Sample<N>],
        test: &[Sample<N>],
        name: &str,
        unit: &str,
        report: &mut Vec<String>,
    ) -> Option<[f64; N]> {
        let (Some(baseline), Some(candidate)) = (solve(sim), solve(real)) else {
            report.push(format!(
                "{name} · need more independent samples ({} sim, {} real)",
                sim.len(),
                real.len()
            ));
            return None;
        };
        let (check, scope) = if self.test.is_empty() {
            (real, "training")
        } else {
            (test, "held out")
        };
        if check.len() < 4 * N {
            report.push(format!("{name} · insufficient held-out coverage"));
            return None;
        }
        let before = error(check, &baseline.coefficients);
        let after = if self.test.is_empty() {
            candidate.rms
        } else {
            error(check, &candidate.coefficients)
        };
        report.push(format!(
            "{name} · {scope} RMS {before:.4} → {after:.4} {unit} · {} fit / {} check",
            candidate.n,
            check.len()
        ));
        if !before.is_finite() || !after.is_finite() || after >= before {
            report.push("No improvement over the simulated model.".into());
            return None;
        }
        Some(candidate.coefficients)
    }
}

#[cfg(test)]
mod fixtures;
#[cfg(test)]
mod simulation_test;
#[cfg(test)]
mod tests;
