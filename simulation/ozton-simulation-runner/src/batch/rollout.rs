use ozton_analysis::route::RouteEvent;
use ozton_simulator::behavior::{Library, Report, Trace};

use super::*;
mod launch;
pub(super) mod process;
mod telemetry;

/// Request options for `run_single_rollout`.
#[derive(Clone, Debug)]
pub struct SingleRolloutRequest<'a> {
    pub binary: &'a Path,
    pub project_root: &'a Path,
    pub field_id: &'a str,
    pub route: &'a str,
    pub duration_s: f64,
    pub seed: u64,
    pub pose_jitter: Option<(f64, f64, f64)>,
    pub physics_params: Option<&'a PhysicsParams>,
    pub params_file: Option<&'a Path>,
    pub save_log_path: Option<&'a Path>,
    pub env_overrides: &'a BTreeMap<String, String>,
    pub robot_spec: Option<&'a SimRobotSpec>,
}

pub(super) fn next_unique_tag() -> u64 {
    let seq = UNIQUE_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .subsec_nanos() as u64;
    (u64::from(std::process::id()) << 32) ^ (seq << 12) ^ (nanos & 0xFFF)
}

/// Run a single headless simulation rollout against a pre-built robot binary.
pub fn run_single_rollout(req: &SingleRolloutRequest<'_>) -> Result<RolloutOutcome, RunError> {
    let inputs = Inputs::load(
        req.project_root,
        ozton_simulator::games::ProjectGame::read(req.project_root)?,
        None,
        std::iter::once(req.route),
        |key| {
            req.env_overrides
                .get(key)
                .cloned()
                .or_else(|| std::env::var(key).ok())
        },
    )?;
    let _permit = jobs::try_worker()?
        .ok_or_else(|| RunError::Sim("No simulation worker available".into()))?;
    run_rollout(req, &inputs, None, Some(req.project_root), None)
}

pub(super) fn run_rollout(
    req: &SingleRolloutRequest<'_>,
    inputs: &Inputs,
    draft_start: Option<ozton_simulator::launch::Start>,
    project_card: Option<&Path>,
    monitor: Option<&jobs::live::Monitor<'_>>,
) -> Result<RolloutOutcome, RunError> {
    use ozton_simulator::local_socket::{UnixListener, temp_root};

    let game = inputs.game;
    let layout = game.layout(req.field_id)?;
    let duration = rollout_duration(req.duration_s)?;
    let duration_s = duration.as_secs_f64();
    let mode = inputs.mode;
    let standalone_route = if monitor.is_none()
        && match mode {
            RunMode::Autonomous => true,
            RunMode::Match(timing) => timing.autonomous_s > 0,
            _ => false,
        } {
        let setup = match layout.mode {
            ozton_simulator::MatchMode::CodingSkills | ozton_simulator::MatchMode::DriverSkills => {
                "skills"
            }
            _ => "match",
        };
        let alliance = match req
            .env_overrides
            .get("OZTON_SIM_ALLIANCE")
            .map(String::as_str)
        {
            Some("red") => "red",
            Some("blue") => "blue",
            _ if req.route.to_ascii_lowercase().contains("red") => "red",
            _ => "blue",
        };
        Some(jobs::Route {
            label: req.route.into(),
            field: req.field_id.into(),
            placement: None,
            pose: None,
            binding: Some(jobs::Choice {
                setup: setup.into(),
                alliance: alliance.into(),
                side: "right".into(),
            }),
        })
    } else {
        None
    };
    let route = monitor
        .map(|monitor| monitor.route)
        .or(standalone_route.as_ref());
    let bound = route.is_some_and(|route| route.binding.is_some());
    let goal = inputs.goals.get(req.route);
    let cancelled = || monitor.is_some_and(|m| m.cancel.is_cancelled());

    let socket_dir = tempfile::Builder::new()
        .prefix("ozton-sim-")
        .tempdir_in(temp_root())?;
    let socket_path = socket_dir.path().join("ipc.sock");

    let listener = UnixListener::bind(&socket_path)
        .map_err(|e| RunError::Sim(format!("Could not bind sim IPC socket: {e}")))?;
    listener.set_nonblocking(true)?;

    let launch::Launch {
        mut cmd,
        field,
        trace,
    } = launch::prepare(
        req,
        &inputs.profiles,
        socket_dir.path(),
        draft_start,
        project_card,
        monitor,
        bound,
        duration_s,
    )?;
    let clock =
        crate::recording::SimulationClock::new(req.robot_spec.map(|spec| spec.name.as_str()))?
            .with_game(game)
            .with_field(&field);
    let mut metadata = Vec::new();
    clock.encode_source(&mut metadata)?;
    let mut receiver = Decoder::default();
    receiver.push(&metadata);
    let mut rows = Vec::new();
    for packet in receiver.by_ref() {
        rows.push(log::Row::from_packet(&packet, rows.len() + 1));
    }
    let mut log_writer = if let Some(path) = req.save_log_path {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        Some(log::RecordingFile::compact(path, &metadata)?)
    } else {
        None
    };

    let (child, mut stream) =
        process::Robot::connect(&mut cmd, listener, socket_dir.path(), req.seed, cancelled)?;
    let startup = match route {
        Some(route) => jobs::select_and_start(
            &mut stream,
            route,
            mode,
            ozton_simulator::protocol::SimSpeed::Sprint,
            cancelled,
        )?,
        None => Vec::new(),
    };
    let start = Instant::now();
    let capture_result = telemetry::receive(
        req,
        &mut stream,
        &startup,
        bound,
        receiver,
        &mut rows,
        &mut log_writer,
        monitor,
        mode,
        draft_start,
        start,
        duration,
    );
    drop(stream);
    child.finish(cancelled());
    let sync_result = log_writer.map_or(Ok(()), |mut writer| writer.sync());
    let telemetry::Capture {
        truth,
        latest_score,
        expects_route,
        completed_event,
        execution_s,
        stopped_event,
        selected,
        draft_ready,
    } = capture_result?;
    sync_result?;
    if let Some(m) = monitor {
        jobs::check(m.cancel)?;
    }
    if bound && !selected {
        return Err(RunError::Sim(format!(
            "No matching route start for {:?}. Check sim_routes, mode and SDK revision.",
            req.route
        )));
    }
    if draft_start.is_some() && !draft_ready {
        return Err(RunError::Sim(
            "Update the project SDK to test the in-memory behavior draft.".into(),
        ));
    }

    let sim_duration_s = truth
        .last()
        .map(|t| t.time_us as f64 * 1e-6)
        .ok_or_else(|| RunError::Sim("Missing simulation clock observations".into()))?;

    let stop_reason = stopped_event.or_else(|| {
        completion::incomplete_reason(
            mode,
            expects_route,
            completed_event.is_some(),
            truth.last().map(|t| t.time_us),
            duration_s,
        )
    });
    let session = log::Session::from_rows(rows, 0);
    let mut outcome = analyze_rollout_capture(
        req.seed,
        req.field_id,
        &session,
        &truth,
        latest_score,
        completed_event,
        execution_s,
        stop_reason,
        sim_duration_s,
        req.save_log_path.map(Path::to_path_buf),
        req.robot_spec,
    );
    if let Some(goal) = goal {
        goal.evaluate(&mut outcome);
    }
    if let Some(trace) = trace {
        let report = Report::read(&trace)
            .map_err(|e| RunError::Sim(format!("Behavior trace {}: {e}", trace.display())))?;
        if report.events.is_empty() {
            return Err(RunError::Sim("No behavior events recorded".into()));
        }
        outcome
            .failed_criteria
            .extend(report.failures.iter().cloned());
        outcome.failed_criteria.extend(
            report
                .pending
                .iter()
                .map(|id| format!("{id}: unfinished assertion")),
        );
        if !outcome.failed_criteria.is_empty() {
            outcome.success = Some(false)
        } else if report.events.iter().any(|e| e.kind == "passed") && outcome.success.is_none() {
            outcome.success = Some(outcome.stop_reason.is_none());
        }
        outcome.behavior = Some(report);
    }
    Ok(outcome)
}
