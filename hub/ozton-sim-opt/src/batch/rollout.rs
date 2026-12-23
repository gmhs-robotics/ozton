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
pub fn run_single_rollout(req: &SingleRolloutRequest<'_>) -> Result<RolloutOutcome, OptError> {
    use ozton_sim_core::local_socket::{UnixListener, UnixStream, temp_root};

    if !req.duration_s.is_finite() {
        return Err(OptError::Sim("duration must be finite".into()));
    }
    let duration_s = (req.duration_s.clamp(1.0, 360.0) * 100.).round() / 100.;
    let mode = RunMode::resolve(|key| {
        req.env_overrides
            .get(key)
            .cloned()
            .or_else(|| std::env::var(key).ok())
    })
    .map_err(|err| OptError::Sim(format!("Invalid OZTON_SIM_TIMING: {err}")))?;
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
        .map_err(|e| OptError::Sim(format!("Could not bind sim IPC socket: {e}")))?;
    listener.set_nonblocking(true)?;

    use ozton_sim_core::behavior::{Library, Report, Trace};
    let profiles = Library::load(req.project_root).map_err(OptError::Sim)?;
    let assigned = !profiles.assigned(req.route).is_empty();
    let trace = req
        .save_log_path
        .map(Trace::path)
        .unwrap_or_else(|| socket_dir.path().join("behavior.jsonl"));
    let mut cmd = Command::new(req.binary);
    cmd.env_remove(Trace::ENV)
        .env_remove("OZTON_SIM_BEHAVIOR_STRESS");
    if assigned {
        cmd.env(Trace::ENV, std::path::absolute(&trace)?);
    }
    cmd.current_dir(req.project_root)
        .env("OZTON_SIM_SOCKET", &socket_path)
        .env("OZTON_SIM_ROUTE", req.route)
        .env("OZTON_SIM_FIELD", req.field_id)
        .env("OZTON_SIM_SPEED", "sprint")
        .env(
            "OZTON_SIM_DISPLAY",
            if req.save_log_path.is_some() {
                "1"
            } else {
                "0"
            },
        )
        .env("OZTON_SIM_SEED", req.seed.to_string())
        .env("OZTON_SIM_DURATION_S", format!("{duration_s:.2}"))
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());

    if let Some((dx, dy, dh)) = req.pose_jitter {
        cmd.env("OZTON_SIM_POSE_JITTER", format!("{dx:.6},{dy:.6},{dh:.6}"));
    }
    if let Some(p) = &params_file_path {
        cmd.env("OZTON_SIM_PARAMS_FILE", p);
    }
    for (k, v) in req.env_overrides {
        cmd.env(k, v);
    }

    let clock =
        crate::recording::SimulationClock::new(req.robot_spec.map(|spec| spec.name.as_str()))?;
    let mut log_writer = if let Some(path) = req.save_log_path {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let mut metadata = Vec::new();
        clock.encode_source(&mut metadata)?;
        Some(log::RecordingFile::create(path, &metadata)?)
    } else {
        None
    };

    let mut child = cmd
        .spawn()
        .map_err(|e| OptError::Sim(format!("Could not start simulated robot binary: {e}")))?;

    let wait_start = Instant::now();
    let mut stream: UnixStream = loop {
        match listener.accept() {
            Ok((s, _)) => {
                let _ = s.set_nonblocking(true);
                break s;
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                if let Ok(Some(status)) = child.try_wait() {
                    return Err(OptError::Sim(format!(
                        "Simulated robot exited ({status}) before connecting to IPC socket"
                    )));
                }
                if wait_start.elapsed() > Duration::from_secs(10) {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(OptError::Sim(
                        "Timed out waiting for simulated robot to connect".into(),
                    ));
                }
                std::thread::sleep(Duration::from_millis(4));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(OptError::Sim(format!("Sim socket accept failed: {e}")));
            }
        }
    };

    let mut raw_log_bytes = Vec::<u8>::with_capacity(64 * 1024);
    clock.write_header(&mut raw_log_bytes)?;

    let mut receiver = Decoder::default();
    let mut rx_buf = Vec::<u8>::with_capacity(16_384);
    let mut tmp = [0u8; 4096];
    let mut truth = Vec::<TruthSnapshot>::with_capacity(2048);
    let mut latest_score: Option<ScoreBreakdown> = None;
    let mut expects_route = false;
    let mut completed_event: Option<String> = None;
    let mut stopped_event: Option<String> = None;
    let mut finish_us = None;
    let mut last_pieces_us = None;
    let mut frame = Vec::new();
    let mut snapshots = crate::recording::SnapshotEncoder::default();
    let mut capture_result = Ok(());
    let start = Instant::now();
    let deadline = start + Duration::from_secs_f64(duration_s + 5.0);
    let mut total_rows = 0usize;

    'capture: loop {
        if Instant::now() >= deadline {
            let quit_frame = encode_frame(CMD_QUIT, &[]);
            let _ = stream.write_all(&quit_frame);
            break;
        }

        let mut got_data = false;
        let mut eof = false;
        loop {
            match stream.read(&mut tmp) {
                Ok(0) => {
                    eof = true;
                    break;
                }
                Ok(n) => {
                    rx_buf.extend_from_slice(&tmp[..n]);
                    got_data = true;
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => {
                    eof = true;
                    break;
                }
            }
        }

        while rx_buf.len() >= 5 {
            let kind = rx_buf[0];
            let len = u32::from_le_bytes([rx_buf[1], rx_buf[2], rx_buf[3], rx_buf[4]]) as usize;
            if rx_buf.len() < 5 + len {
                break;
            }
            let body = &rx_buf[5..5 + len];
            match kind {
                MSG_OZLOG => {
                    receiver.push(body);
                    for packet in receiver.by_ref() {
                        let bytes = packet.bytes();
                        raw_log_bytes.extend_from_slice(bytes);
                        if let Some(w) = log_writer.as_mut()
                            && capture_result.is_ok()
                        {
                            capture_result = w.append(bytes);
                        }
                        total_rows += 1;
                        let row = log::Row::from_packet(&packet, total_rows);
                        if row.kind == "EVENT"
                            && let Some(text) = row.label("message").or_else(|| row.label("text"))
                        {
                            expects_route |= text == "Autonomous route required"
                                || text.starts_with("Starting route");
                            if text.contains("Completed route") && completed_event.is_none() {
                                completed_event = Some(text.to_owned());
                                if matches!(mode, RunMode::Autonomous) {
                                    finish_us.get_or_insert(
                                        row.timestamp_us
                                            .unwrap_or_default()
                                            .saturating_add(250_000),
                                    );
                                }
                            } else if (text.contains("stopped (")
                                || text.contains("Auton stopped")
                                || text.contains("Fault")
                                || (matches!(mode, RunMode::Autonomous)
                                    && text.starts_with("Aborted route")))
                                && stopped_event.is_none()
                            {
                                stopped_event = Some(text.to_owned());
                                finish_us.get_or_insert(
                                    row.timestamp_us.unwrap_or_default().saturating_add(250_000),
                                );
                            }
                        }
                    }
                }
                MSG_TRUTH => {
                    if let Some(snap) = TruthSnapshot::decode(body) {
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
                                    crate::recording::KIND_SIM_BODIES,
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
                                MSG_PIECES
                                    if last_pieces_us.is_none_or(|last| {
                                        time_us.saturating_sub(last) >= 65_000
                                    }) =>
                                {
                                    last_pieces_us = Some(time_us);
                                    crate::recording::encode_pieces_frame(
                                        &mut frame,
                                        time_us,
                                        &WirePiece::decode_batch(body),
                                    )?;
                                }
                                MSG_SCORE if let Some(score) = &latest_score => {
                                    crate::recording::encode_score_frame(
                                        &mut frame, time_us, score,
                                    )?;
                                }
                                MSG_STATS if let Some(stats) = decode_stats(body) => {
                                    crate::recording::encode_stats_frame(
                                        &mut frame, time_us, &stats,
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
            rx_buf.drain(..5 + len);
        }

        if eof {
            break;
        }
        if !got_data {
            std::thread::sleep(Duration::from_millis(3));
        }
    }

    let _ = child.kill();
    let _ = child.wait();
    let sync_result = log_writer.map_or(Ok(()), |mut writer| writer.sync());
    capture_result.and(sync_result)?;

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
    let mut outcome = analyze_rollout_capture(
        req.seed,
        req.field_id,
        &raw_log_bytes,
        &truth,
        latest_score,
        completed_event,
        stop_reason,
        sim_duration_s,
        req.save_log_path.map(Path::to_path_buf),
        req.robot_spec,
    )?;
    if let Some(goal) = goal {
        goal.evaluate(&mut outcome);
    }
    if assigned {
        let report = Report::read(&trace)
            .map_err(|e| OptError::Sim(format!("Behavior trace {}: {e}", trace.display())))?;
        if report.events.is_empty() {
            return Err(OptError::Sim("No behavior events recorded".into()));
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
