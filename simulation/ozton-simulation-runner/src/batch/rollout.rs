use ozton_analysis::route::RouteEvent;
use ozton_simulator::behavior::{Library, Report, Trace};

use super::*;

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

struct TempFileGuard(PathBuf);

impl Drop for TempFileGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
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
    let profiles = Library::load(req.project_root)?;
    run_rollout(req, &profiles, false, true)
}

pub(super) fn run_single_rollout_with_profiles(
    req: &SingleRolloutRequest<'_>,
    profiles: &Library,
) -> Result<RolloutOutcome, RunError> {
    run_rollout(req, profiles, false, false)
}

pub(super) fn run_rollout(
    req: &SingleRolloutRequest<'_>,
    profiles: &Library,
    require_draft_support: bool,
    project_card: bool,
) -> Result<RolloutOutcome, RunError> {
    use ozton_simulator::local_socket::{UnixListener, UnixStream, temp_root};

    let game = ozton_simulator::games::ProjectGame::read(req.project_root)?;
    game.layout(req.field_id)?;
    let duration = rollout_duration(req.duration_s)?;
    let duration_s = duration.as_secs_f64();
    let mode = RunMode::resolve(game, |key| {
        req.env_overrides
            .get(key)
            .cloned()
            .or_else(|| std::env::var(key).ok())
    })
    .map_err(|err| RunError::Sim(format!("Invalid OZTON_SIM_TIMING: {err}")))?;
    let goal = if matches!(mode, RunMode::Autonomous) {
        goal::Goal::load(req.project_root, req.route)?
    } else {
        None
    };
    let tag = next_unique_tag();

    let socket_dir = tempfile::Builder::new()
        .prefix("ozton-opt-")
        .tempdir_in(temp_root())?;
    let socket_path = socket_dir.path().join("ipc.sock");

    let mut _params_guard: Option<TempFileGuard> = None;
    let params_file_path: Option<PathBuf> = if let Some(p) = req.params_file {
        Some(p.to_path_buf())
    } else if let Some(params) = req.physics_params {
        let tmp_params = std::env::temp_dir().join(format!("ozton-opt-params-{tag}.json"));
        crate::save_physics_params(&tmp_params, params)?;
        _params_guard = Some(TempFileGuard(tmp_params.clone()));
        Some(tmp_params)
    } else {
        None
    };

    let listener = UnixListener::bind(&socket_path)
        .map_err(|e| RunError::Sim(format!("Could not bind sim IPC socket: {e}")))?;
    listener.set_nonblocking(true)?;

    let assigned = !profiles.assigned(req.route).is_empty();
    let trace = req
        .save_log_path
        .map(Trace::path)
        .unwrap_or_else(|| socket_dir.path().join("behavior.jsonl"));
    let mut settings = ozton_simulator::launch::Settings::from_environment();
    settings.set(Library::LAUNCH_SETTING, serde_json::to_string(profiles)?);
    settings.remove(Trace::ENV);
    if assigned {
        settings.set(Trace::ENV, std::path::absolute(&trace)?.to_string_lossy());
    }
    let scene = if req.save_log_path.is_some() {
        "1"
    } else {
        "0"
    };
    settings.set("OZTON_SIM_SOCKET", socket_path.to_string_lossy());
    settings.set("OZTON_SIM_ROUTE", req.route);
    settings.set("OZTON_SIM_FIELD", req.field_id);
    settings.set("OZTON_SIM_SPEED", "sprint");
    settings.set("OZTON_SIM_SCENE", scene);
    settings.set("OZTON_SIM_DISPLAY", scene);
    settings.set("OZTON_SIM_SEED", req.seed.to_string());
    settings.set("OZTON_SIM_DURATION_S", duration_s.to_string());

    if let Some((dx, dy, dh)) = req.pose_jitter {
        settings.set("OZTON_SIM_POSE_JITTER", format!("{dx:.6},{dy:.6},{dh:.6}"));
    }
    if let Some(p) = &params_file_path {
        settings.set("OZTON_SIM_PARAMS_FILE", p.to_string_lossy());
    }
    for (k, v) in req.env_overrides {
        settings.set(k, v);
    }
    // Parallel candidates must never race to create the same firmware log.
    if !project_card {
        settings.remove("OZTON_SIM_SD_DIRECTORY");
    } else if settings.get("OZTON_SIM_SD_DIRECTORY").is_none() {
        settings.mount_project_sd(req.project_root)?;
    }
    let mut cmd = Command::new(req.binary);
    settings.configure_child(&mut cmd)?;
    let mut output = ozton_simulator::launch::Output::redirect(&mut cmd)?;
    cmd.current_dir(req.project_root);
    // A recorded run needs the firmware's own diagnostics if it terminates
    // before the last telemetry frame. Keep parallel search workers quiet.
    if req.save_log_path.is_none() {
        cmd.stderr(Stdio::null());
    }

    let clock =
        crate::recording::SimulationClock::new(req.robot_spec.map(|spec| spec.name.as_str()))?
            .with_game(game)
            .with_field(settings.get("OZTON_SIM_FIELD").unwrap_or(req.field_id));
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

    let mut child = cmd
        .spawn()
        .map_err(|e| RunError::Sim(format!("Could not start simulated robot binary: {e}")))?;

    let wait_start = Instant::now();
    let mut stream: UnixStream = loop {
        match listener.accept() {
            Ok((s, _)) => {
                let timeout = Some(Duration::from_millis(25));
                if let Err(e) = s
                    .set_nonblocking(false)
                    .and_then(|()| s.set_read_timeout(timeout))
                    .and_then(|()| s.set_write_timeout(timeout))
                {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(e.into());
                }
                break s;
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                if let Ok(Some(status)) = child.try_wait() {
                    return Err(RunError::Sim(format!(
                        "Simulated robot exited ({status}) before connecting to IPC socket"
                    )));
                }
                if wait_start.elapsed() > Duration::from_secs(10) {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(RunError::Sim(
                        "Timed out waiting for simulated robot to connect".into(),
                    ));
                }
                std::thread::sleep(Duration::from_millis(4));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(RunError::Sim(format!("Sim socket accept failed: {e}")));
            }
        }
    };

    let mut frames = FrameDecoder::with_capacity(16_384);
    let mut tmp = [0u8; 16_384];
    let mut truth = Vec::<TruthSnapshot>::with_capacity(2048);
    let mut latest_score: Option<ScoreRecord> = None;
    let mut expects_route = false;
    let mut completed_event: Option<String> = None;
    let mut stopped_event: Option<String> = None;
    let mut finish_us = None;
    let mut frame = Vec::new();
    let mut snapshots = crate::recording::SnapshotEncoder::default();
    let mut capture_result = Ok(());
    let mut draft_ready = false;
    let start = Instant::now();
    let deadline = start + duration + Duration::from_secs(5);

    'capture: loop {
        if Instant::now() >= deadline {
            let quit_frame = encode_frame(CMD_QUIT, &[]);
            let _ = stream.write_all(&quit_frame);
            break;
        }

        match stream.read(&mut tmp) {
            Ok(0) => {
                capture_result = capture_result.and(frames.finish());
                break;
            }
            Ok(n) => frames.push(&tmp[..n]),
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => {
                capture_result = capture_result.and(Err(e));
                break;
            }
        }

        while let Some((kind, body)) = frames.next_frame() {
            match kind {
                ozton_simulator::protocol::MSG_BEHAVIOR_DRAFT_READY if body.is_empty() => {
                    draft_ready = true;
                }
                MSG_OZLOG | ozton_simulator::protocol::MSG_STDOUT => {
                    let mut consume = |bytes: &[u8]| {
                        receiver.push(bytes);
                        for packet in receiver.by_ref() {
                            let bytes = packet.bytes();
                            if let Some(w) = log_writer.as_mut()
                                && capture_result.is_ok()
                            {
                                capture_result = w.append(bytes);
                            }
                            let row = log::Row::from_packet(&packet, rows.len() + 1);
                            let event = RouteEvent::read(&row);
                            let stop = match event {
                                Some((RouteEvent::Required | RouteEvent::Started, _)) => {
                                    expects_route = true;
                                    None
                                }
                                Some((RouteEvent::Completed, text)) => {
                                    completed_event.get_or_insert_with(|| text.to_owned());
                                    None
                                }
                                Some((RouteEvent::Aborted, _))
                                    if !matches!(mode, RunMode::Autonomous) =>
                                {
                                    None
                                }
                                Some((_, text)) => Some(text),
                                // Device faults are independent of the autonomous event source.
                                None if row.kind == "EVENT" => row
                                    .label("message")
                                    .or_else(|| row.label("text"))
                                    .filter(|text| {
                                        text.starts_with("Fault ")
                                            || text.starts_with("Control fault (")
                                    }),
                                None => None,
                            };
                            if let Some(text) = stop {
                                stopped_event.get_or_insert_with(|| text.to_owned());
                            }
                            if stop.is_some()
                                || (matches!(event, Some((RouteEvent::Completed, _)))
                                    && matches!(mode, RunMode::Autonomous))
                            {
                                finish_us.get_or_insert_with(|| {
                                    row.timestamp_us.unwrap_or_default().saturating_add(250_000)
                                });
                            }
                            rows.push(row);
                        }
                    };
                    if kind == MSG_OZLOG {
                        consume(body);
                    } else if let Err(error) = output.read_until(body, consume) {
                        capture_result = capture_result.and(Err(error));
                        break 'capture;
                    }
                }
                MSG_TRUTH => {
                    if let Some(snap) = TruthSnapshot::decode(body) {
                        if require_draft_support && !draft_ready {
                            break 'capture;
                        }
                        // End on a fixed simulation timestamp, independent of CPU speed
                        // and the number of frames returned by each socket read.
                        if finish_us.is_some_and(|end| snap.time_us >= end) {
                            let _ = stream.write_all(&encode_frame(CMD_QUIT, &[]));
                            break 'capture;
                        }
                        if let Some(w) = log_writer.as_mut() {
                            capture_result = capture_result
                                .and_then(|()| snapshots.encode(&mut frame, &snap))
                                .and_then(|()| w.append(&frame));
                        }
                        truth.push(snap);
                    }
                }
                MSG_PIECES | MSG_JOINTS | MSG_SCORE | MSG_STATS | MSG_DISPLAY | MSG_BODIES => {
                    if kind == MSG_SCORE {
                        latest_score = decode_score(body);
                    }
                    if let Some(w) = log_writer.as_mut() {
                        let time_us = truth.last().map_or(0, |t| t.time_us);
                        capture_result = capture_result.and_then(|()| {
                            match kind {
                                MSG_BODIES => crate::recording::encode_chunked_frame(
                                    &mut frame,
                                    crate::recording::BODY_POSES,
                                    time_us,
                                    body,
                                )?,
                                MSG_DISPLAY => crate::recording::encode_display_frames(
                                    &mut frame, time_us, body,
                                )?,
                                MSG_JOINTS => crate::recording::encode_joints_frame(
                                    &mut frame,
                                    time_us,
                                    &decode_joints(body),
                                )?,
                                MSG_PIECES => crate::recording::encode_chunked_frame(
                                    &mut frame,
                                    crate::recording::FIELD_OBJECTS,
                                    time_us,
                                    body,
                                )?,
                                MSG_STATS if let Some(stats) = decode_stats(body) => {
                                    crate::recording::encode_hardware(&mut frame, &stats)?;
                                }
                                MSG_SCORE if let Some(score) = &latest_score => {
                                    crate::recording::encode_score_frame(
                                        &mut frame, time_us, score,
                                    )?;
                                }
                                _ => return Ok(()),
                            }
                            w.append(&frame)
                        });
                    }
                }
                _ => {}
            }
        }
    }

    drop(stream);
    let _ = child.kill();
    let _ = child.wait();
    let sync_result = log_writer.map_or(Ok(()), |mut writer| writer.sync());
    capture_result.and(sync_result)?;
    if require_draft_support && !draft_ready {
        return Err(RunError::Sim(
            "Update the project SDK to test the in-memory behavior draft.".into(),
        ));
    }

    let wall_elapsed_s = start.elapsed().as_secs_f64();
    let sim_duration_s = truth
        .last()
        .map(|t| t.time_us as f64 * 1e-6)
        .filter(|&d| d > 0.0)
        .unwrap_or(wall_elapsed_s);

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
        stop_reason,
        sim_duration_s,
        req.save_log_path.map(Path::to_path_buf),
        req.robot_spec,
    );
    if let Some(goal) = goal {
        goal.evaluate(&mut outcome);
    }
    if assigned {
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
