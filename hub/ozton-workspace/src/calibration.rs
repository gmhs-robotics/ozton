use std::path::{Path, PathBuf};

use ozton_analysis::calibration::{fit_recordings, Run, SessionFit};
use ozton_robot::calibration::Calibration;
use ozton_simulation_runner::{
    batch::jobs::{Choice, Logs, Plan},
    BatchRolloutConfig,
};
use ozton_simulator::{
    behavior::Library, games::ProjectGame, launch::Start, MatchMode, SimFidelity, SimRobotSpec,
};

pub fn fit_sessions(paths: &[PathBuf], root: &Path, current: &Calibration) -> SessionFit {
    fit_recordings(paths, root, current, |runs| baseline(root, runs))
}

fn baseline(root: &Path, runs: &[Run]) -> Result<PathBuf, String> {
    let reference = runs.first().ok_or("Missing physical robot recording.")?;
    let plan = plan(root, reference, runs)?;
    let outcome = plan
        .wait(Some(&Library::default()))
        .map_err(|error| error.to_string())?
        .outcomes
        .into_iter()
        .next()
        .ok_or("Simulation job produced no recording.")?;
    if !outcome.completed {
        return Err(outcome
            .stop_reason
            .unwrap_or_else(|| "The simulated route did not complete.".into()));
    }
    outcome
        .log_path
        .ok_or_else(|| "Simulation recording was not saved.".into())
}

fn plan(root: &Path, reference: &Run, runs: &[Run]) -> Result<Plan, String> {
    let spec = SimRobotSpec::discover(root).map_err(|error| error.to_string())?;
    let game = ProjectGame::read(root).map_err(|error| error.to_string())?;
    let start = spec.start_poses.get(&reference.label);
    let recorded_field = runs.iter().find_map(|run| run.field_id);
    let layout = game
        .resolve(
            &reference.label,
            recorded_field,
            start.and_then(|start| start.field_id.as_deref()),
        )
        .map_err(|error| error.to_string())?;
    let setup = match layout.mode {
        MatchMode::DriverSkills | MatchMode::CodingSkills => "skills",
        _ => "match",
    };
    let alliance = reference
        .alliance
        .as_deref()
        .filter(|value| matches!(*value, "blue" | "red"))
        .ok_or("Route start is missing a valid alliance.")?;
    let side = reference
        .side
        .as_deref()
        .filter(|value| matches!(*value, "left" | "right"))
        .ok_or("Route start is missing a valid side.")?;
    let duration = runs.iter().map(|run| run.duration).fold(0.0, f64::max);
    // Allow startup and a slower simulated execution to finish the callback.
    let mut plan = Plan::batch(BatchRolloutConfig {
        project_root: root.to_owned(),
        field_id: layout.id.into(),
        route: reference.label.clone(),
        duration_s: duration.max(8.0) * 1.5 + 5.0,
        seeds: vec![0],
        pose_jitter_m: 0.0,
        heading_jitter_rad: 0.0,
        mode: Some("auton".into()),
        timing: None,
        workers: 1,
    });
    plan.label = format!("Calibration · {}", reference.label);
    plan.logs = Logs::All;
    plan.draft = Some((SimFidelity::ultra(), Start::default()));
    plan.routes[0].binding = Some(Choice {
        setup: setup.into(),
        alliance: alliance.into(),
        side: side.into(),
    });
    // Preserve any authored preload while overriding the chassis pose with the recorded start.
    plan.routes[0].placement = start.map(|_| reference.label.clone());
    let start = reference.start;
    plan.routes[0].pose = Some([start.x_m, start.y_m, start.heading_rad]);
    Ok(plan)
}
