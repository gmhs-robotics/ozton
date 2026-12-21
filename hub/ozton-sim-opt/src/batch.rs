//! Headless parallel simulation runner, host binary builder, and autonomous
//! parameter optimizer powered by Rayon and `ozton_sim_core::protocol`.

use std::{
    collections::BTreeMap,
    fs::OpenOptions,
    io::{BufWriter, ErrorKind, Read, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{
        Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

use ozton_analysis::log;
use ozton_diagnostics::wire::{Packet, transport::Receiver};
use ozton_sim_core::{
    FieldRegistry, MatchMode, PhysicsParams, ScoreBreakdown, SensorKind, SimRng, SimRobotSpec,
    protocol::{
        CMD_QUIT, MSG_BODIES, MSG_DISPLAY, MSG_JOINTS, MSG_PIECES, MSG_SCORE, MSG_SERIAL,
        MSG_TRUTH, TruthSnapshot, WirePiece, decode_joints, decode_score, encode_frame,
    },
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{BatchReport, BatchRolloutConfig, OptError, RolloutEvent, RolloutOutcome};

static UNIQUE_SEQ: AtomicU64 = AtomicU64::new(1);
static HOST_BUILD: Mutex<()> = Mutex::new(());

/// Axis specification for autonomous parameter sweeps and optimization.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ParamAxis {
    pub env_var: String,
    pub min: f64,
    pub max: f64,
    pub steps: usize,
}

/// Configuration for parallel autonomous parameter optimization.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AutonOptConfig {
    pub project_root: PathBuf,
    pub field_id: String,
    pub route: String,
    pub duration_s: f64,
    #[serde(default)]
    pub axes: Vec<ParamAxis>,
    #[serde(default)]
    pub candidates: Vec<BTreeMap<String, String>>,
    pub seeds: Vec<u64>,
    pub pose_jitter_m: f64,
    pub heading_jitter_rad: f64,
    pub workers: usize,
    pub rebuild: bool,
    #[serde(default)]
    pub physics_params: Option<PhysicsParams>,
}

/// Aggregated evaluation of one candidate parameter set across robustness seeds.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AutonCandidateEval {
    pub candidate_index: usize,
    pub params: BTreeMap<String, String>,
    pub mean_objective: f64,
    pub completion_rate: f64,
    pub mean_score: f64,
    pub mean_duration_s: f64,
    pub mean_collision_time_s: f64,
    pub outcomes: Vec<RolloutOutcome>,
}

/// Ranked leaderboard and optimal parameter set from `optimize_auton`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AutonOptReport {
    pub best_params: BTreeMap<String, String>,
    pub best_objective: f64,
    pub total_evaluations: usize,
    pub leaderboard: Vec<AutonCandidateEval>,
}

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

fn next_unique_tag() -> u64 {
    let seq = UNIQUE_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .subsec_nanos() as u64;
    (u64::from(std::process::id()) << 32) ^ (seq << 12) ^ (nanos & 0xFFF)
}

/// Generate a deterministic per-seed initial pose perturbation `(dx_m, dy_m, dheading_rad)`
/// using `ozton_sim_core::SimRng`.
pub fn pose_jitter_for_seed(
    seed: u64,
    pose_jitter_m: f64,
    heading_jitter_rad: f64,
) -> (f64, f64, f64) {
    if pose_jitter_m <= 0.0 && heading_jitter_rad <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let mut rng = SimRng::new(seed);
    let dx = if pose_jitter_m > 0.0 {
        rng.uniform(-pose_jitter_m, pose_jitter_m)
    } else {
        0.0
    };
    let dy = if pose_jitter_m > 0.0 {
        rng.uniform(-pose_jitter_m, pose_jitter_m)
    } else {
        0.0
    };
    let dh = if heading_jitter_rad > 0.0 {
        rng.uniform(-heading_jitter_rad, heading_jitter_rad)
    } else {
        0.0
    };
    (dx, dy, dh)
}

/// Extract the scalar competition score from a `ScoreBreakdown` given route & field context.
pub fn extract_competition_score(
    score: Option<&ScoreBreakdown>,
    field_id: &str,
    route: &str,
) -> f64 {
    let Some(sb) = score else {
        return 0.0;
    };
    let lower_field = field_id.to_ascii_lowercase();
    let lower_route = route.to_ascii_lowercase();
    if lower_field.contains("skills")
        || matches!(sb.mode, MatchMode::CodingSkills | MatchMode::DriverSkills)
    {
        f64::from(sb.skills_score)
    } else if lower_route.contains("red") {
        f64::from(sb.red_score)
    } else if lower_route.contains("blue") {
        f64::from(sb.blue_score)
    } else {
        f64::from(sb.red_score.max(sb.blue_score).max(sb.skills_score))
    }
}

/// Compute composite autonomous optimization objective:
/// `score * 10.0 + completed_bonus - duration_s - collision_penalty`.
pub fn score_rollout_objective(outcome: &RolloutOutcome, field_id: &str, route: &str) -> f64 {
    let score_pts = extract_competition_score(outcome.score.as_ref(), field_id, route);
    let completed_bonus = if outcome.completed { 100.0 } else { 0.0 };
    let collision_penalty = outcome.collision_time_s * 20.0;
    score_pts * 10.0 + completed_bonus - outcome.duration_s - collision_penalty
}

/// Locate the `hub/ozton-sim` crate directory.
fn find_sim_sdk_dir(project_root: &Path) -> Result<PathBuf, OptError> {
    if let Some(dir) = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .map(|sdk| sdk.join("ozton-sim"))
        .filter(|p| p.join("Cargo.toml").is_file())
    {
        return Ok(dir);
    }
    if let Ok(env_dir) = std::env::var("OZTON_SIM_SDK_PATH") {
        let p = PathBuf::from(env_dir);
        if p.join("Cargo.toml").is_file() {
            return Ok(p);
        }
    }
    for candidate in [
        project_root.join("hub/ozton-sim"),
        project_root.join("ozton/hub/ozton-sim"),
        project_root.join("../ozton/hub/ozton-sim"),
    ] {
        if candidate.join("Cargo.toml").is_file() {
            return Ok(candidate);
        }
    }
    Err(OptError::Sim("Could not locate hub/ozton-sim crate".into()))
}

fn host_target_triple() -> &'static str {
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    {
        "x86_64-unknown-linux-gnu"
    }
    #[cfg(all(target_os = "linux", target_arch = "aarch64"))]
    {
        "aarch64-unknown-linux-gnu"
    }
    #[cfg(all(target_os = "macos", target_arch = "aarch64"))]
    {
        "aarch64-apple-darwin"
    }
    #[cfg(all(target_os = "macos", target_arch = "x86_64"))]
    {
        "x86_64-apple-darwin"
    }
    #[cfg(not(any(
        all(target_os = "linux", target_arch = "x86_64"),
        all(target_os = "linux", target_arch = "aarch64"),
        all(target_os = "macos", target_arch = "aarch64"),
        all(target_os = "macos", target_arch = "x86_64"),
    )))]
    {
        "x86_64-unknown-linux-gnu"
    }
}

fn parse_package_info(cargo_toml: &str, project_root: &Path) -> (String, bool) {
    let mut in_package = false;
    let mut in_features = false;
    let mut pkg_name: Option<String> = None;
    let mut has_logging = false;

    for raw in cargo_toml.lines() {
        let line = raw.trim();
        if line.starts_with('[') {
            in_package = line == "[package]";
            in_features = line == "[features]";
            continue;
        }
        if in_package
            && pkg_name.is_none()
            && let Some(rest) = line.strip_prefix("name")
        {
            let rest = rest.trim();
            if let Some(val) = rest.strip_prefix('=') {
                let cleaned = val.trim().trim_matches('"').trim_matches('\'');
                if !cleaned.is_empty() {
                    pkg_name = Some(cleaned.to_owned());
                }
            }
        }
        if in_features
            && let Some(rest) = line.strip_prefix("logging")
            && rest.trim_start().starts_with('=')
        {
            has_logging = true;
        }
    }

    let name = pkg_name.unwrap_or_else(|| {
        project_root
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("robot")
            .to_owned()
    });
    (name, has_logging)
}

/// Compute the expected compiled host simulator binary path for a robot project.
pub fn expected_host_sim_binary(project_root: &Path) -> Result<(PathBuf, bool), OptError> {
    let target = host_target_triple();
    let target_dir = project_root
        .canonicalize()?
        .join(".ozton")
        .join("sim-target");
    let cargo_toml = std::fs::read_to_string(project_root.join("Cargo.toml")).map_err(|e| {
        OptError::Sim(format!(
            "Could not read {}: {e}",
            project_root.join("Cargo.toml").display()
        ))
    })?;
    let (bin_name, has_logging) = parse_package_info(&cargo_toml, project_root);
    Ok((
        target_dir.join(target).join("debug").join(bin_name),
        has_logging,
    ))
}

/// Build the host robot binary ONCE, patching `vex-sdk-mock` to `hub/ozton-sim`
/// while preserving `Cargo.lock`, using `nix develop` when available on NixOS.
pub fn build_host_sim_binary(project_root: &Path, rebuild: bool) -> Result<PathBuf, OptError> {
    // Host builds temporarily patch the same project lockfile.
    let _build = HOST_BUILD
        .lock()
        .map_err(|_| OptError::Sim("Simulator build lock poisoned".into()))?;
    let (expected_bin, has_logging) = expected_host_sim_binary(project_root)?;
    if !rebuild && expected_bin.is_file() {
        return Ok(expected_bin);
    }

    let sim_sdk = find_sim_sdk_dir(project_root)?;
    let target = host_target_triple();
    let target_dir = project_root
        .canonicalize()?
        .join(".ozton")
        .join("sim-target");

    let lock_path = project_root.join("Cargo.lock");
    let saved_lock = std::fs::read(&lock_path).ok();

    let patch_arg = format!(
        "patch.crates-io.vex-sdk-mock.path=\"{}\"",
        sim_sdk.display()
    );

    let mut cmd = if std::env::var_os("IN_NIX_SHELL").is_some()
        && Command::new("cargo")
            .arg("--version")
            .output()
            .is_ok_and(|o| {
                o.status.success() && String::from_utf8_lossy(&o.stdout).contains("nightly")
            }) {
        Command::new("cargo")
    } else if project_root.join("flake.nix").is_file()
        && Command::new("nix")
            .arg("--version")
            .output()
            .is_ok_and(|o| o.status.success())
    {
        let mut c = Command::new("nix");
        c.args(["develop", ".", "-c", "cargo"]);
        c
    } else {
        Command::new("cargo")
    };

    cmd.current_dir(project_root)
        .args(["build", "--target", target]);
    if has_logging {
        cmd.args(["--features", "logging"]);
    }
    cmd.arg("--target-dir")
        .arg(&target_dir)
        .arg("--config")
        .arg(&patch_arg)
        .arg("--config")
        .arg("profile.dev.opt-level=2");

    let output = cmd.output();

    if let Some(bytes) = saved_lock {
        let _ = std::fs::write(&lock_path, bytes);
    }

    let output = output.map_err(|e| OptError::Sim(format!("Failed to invoke cargo: {e}")))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let tail: Vec<&str> = stderr.lines().rev().take(16).collect();
        let snippet = tail.into_iter().rev().collect::<Vec<_>>().join("\n");
        return Err(OptError::Sim(format!("Sim build failed:\n{snippet}")));
    }

    if !expected_bin.is_file() {
        return Err(OptError::Sim(format!(
            "Built sim binary not found at {}",
            expected_bin.display()
        )));
    }
    Ok(expected_bin)
}

#[cfg(not(unix))]
pub fn run_single_rollout(_req: &SingleRolloutRequest<'_>) -> Result<RolloutOutcome, OptError> {
    Err(OptError::Sim(
        "Headless simulator IPC requires Unix sockets".into(),
    ))
}

/// Run a single headless simulation rollout against a pre-built robot binary.
#[cfg(unix)]
pub fn run_single_rollout(req: &SingleRolloutRequest<'_>) -> Result<RolloutOutcome, OptError> {
    use std::os::unix::net::{UnixListener, UnixStream};

    if !req.duration_s.is_finite() {
        return Err(OptError::Sim("duration must be finite".into()));
    }
    let duration_s = req.duration_s.clamp(1.0, 120.0);
    let tag = next_unique_tag();

    let sock_dir = {
        let tmp = std::env::temp_dir();
        if tmp.as_os_str().len() <= 60 {
            tmp
        } else {
            PathBuf::from("/tmp")
        }
    };
    let socket_path = sock_dir.join(format!("ozton-opt-{tag}.sock"));
    let _socket_guard = TempFileGuard(socket_path.clone());
    let _ = std::fs::remove_file(&socket_path);

    let mut _params_guard: Option<TempFileGuard> = None;
    let params_file_path: Option<PathBuf> = if let Some(p) = req.params_file {
        Some(p.to_path_buf())
    } else if let Some(params) = req.physics_params {
        let tmp_params = std::env::temp_dir().join(format!("ozton-opt-params-{tag}.json"));
        crate::save_calibrated_params(&tmp_params, params)?;
        _params_guard = Some(TempFileGuard(tmp_params.clone()));
        Some(tmp_params)
    } else {
        None
    };

    let listener = UnixListener::bind(&socket_path)
        .map_err(|e| OptError::Sim(format!("Could not bind sim IPC socket: {e}")))?;
    let _ = listener.set_nonblocking(true);

    let mut cmd = Command::new(req.binary);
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

    let mut log_writer = if let Some(path) = req.save_log_path {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let mut w = BufWriter::new(
            OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(path)?,
        );
        crate::recording::write_header(&mut w)?;
        Some(w)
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
    crate::recording::write_header(&mut raw_log_bytes)?;

    let mut receiver = Receiver::default();
    let mut rx_buf = Vec::<u8>::with_capacity(16_384);
    let mut tmp = [0u8; 4096];
    let mut truth = Vec::<TruthSnapshot>::with_capacity(2048);
    let mut latest_score: Option<ScoreBreakdown> = None;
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
                MSG_SERIAL => {
                    receiver.push(body, |packet: Packet| {
                        let bytes = packet.bytes();
                        raw_log_bytes.extend_from_slice(bytes);
                        if let Some(w) = log_writer.as_mut()
                            && capture_result.is_ok()
                        {
                            capture_result = w.write_all(bytes);
                        }
                        total_rows += 1;
                        let row = log::Row::from_packet(&packet, total_rows);
                        if row.kind == "EVENT"
                            && let Some(text) = row
                                .fields
                                .get("message")
                                .or_else(|| row.fields.get("text"))
                                .map(String::as_str)
                        {
                            if text.contains("Completed route") && completed_event.is_none() {
                                completed_event = Some(text.to_owned());
                                finish_us.get_or_insert(
                                    row.timestamp_us.unwrap_or_default().saturating_add(250_000),
                                );
                            } else if (text.contains("stopped (")
                                || text.contains("Auton stopped")
                                || text.contains("Fault"))
                                && stopped_event.is_none()
                            {
                                stopped_event = Some(text.to_owned());
                                finish_us.get_or_insert(
                                    row.timestamp_us.unwrap_or_default().saturating_add(250_000),
                                );
                            }
                        }
                    });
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
                                .and_then(|()| w.write_all(&frame));
                        }
                        truth.push(snap);
                    }
                }
                MSG_PIECES | MSG_JOINTS | MSG_SCORE | MSG_DISPLAY | MSG_BODIES => {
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
                                _ => return Ok(()),
                            }
                            w.write_all(&frame)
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
    capture_result?;
    if let Some(mut w) = log_writer {
        w.flush()?;
        w.get_ref().sync_data()?;
    }

    let wall_elapsed_s = start.elapsed().as_secs_f64();
    let sim_duration_s = truth
        .last()
        .map(|t| t.time_us as f64 * 1e-6)
        .filter(|&d| d > 0.0)
        .unwrap_or(wall_elapsed_s);

    analyze_rollout_capture(
        req.seed,
        req.field_id,
        &raw_log_bytes,
        &truth,
        latest_score,
        completed_event,
        stopped_event,
        sim_duration_s,
        req.save_log_path.map(Path::to_path_buf),
        req.robot_spec,
    )
}

#[allow(clippy::too_many_arguments)]
fn analyze_rollout_capture(
    seed: u64,
    field_id: &str,
    raw_log_bytes: &[u8],
    truth: &[TruthSnapshot],
    score: Option<ScoreBreakdown>,
    completed_event: Option<String>,
    stopped_event: Option<String>,
    duration_s: f64,
    log_path: Option<PathBuf>,
    robot_spec: Option<&SimRobotSpec>,
) -> Result<RolloutOutcome, OptError> {
    let mut max_slip_mps = 0.0_f64;
    let mut collision_time_s = 0.0_f64;
    let mut max_step_jump_mm = 0.0_f64;
    let mut yaw_reversals = 0u32;
    let mut last_omega_sign = 0i8;

    for pair in truth.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let dt = ((b.time_us.saturating_sub(a.time_us)) as f64 * 1e-6).max(0.0);
        if b.colliding {
            collision_time_s += dt;
        }
        max_slip_mps = max_slip_mps
            .max(b.slip_left_mps.abs())
            .max(b.slip_right_mps.abs());
        if dt > 0.0 && dt < 0.1 {
            let actual_step = (b.x_m - a.x_m).hypot(b.y_m - a.y_m);
            let speed = |s: TruthSnapshot| s.vx_mps.hypot(s.vy_mps);
            let max_physical_step = (speed(a).max(speed(b)) + 0.5) * dt;
            let excess_mm = (actual_step - max_physical_step).max(0.0) * 1000.0;
            if excess_mm > max_step_jump_mm {
                max_step_jump_mm = excess_mm;
            }
        }
        if b.vy_mps > 0.25 && b.omega_radps.abs() > 0.45 {
            let sign = if b.omega_radps > 0.0 { 1 } else { -1 };
            if last_omega_sign != 0 && sign != last_omega_sign {
                yaw_reversals += 1;
            }
            last_omega_sign = sign;
        } else if b.vy_mps.abs() < 0.08 {
            last_omega_sign = 0;
        }
    }

    let truth_at = |time_s: f64| -> Option<TruthSnapshot> {
        if truth.is_empty() {
            return None;
        }
        let target_us = (time_s.max(0.0) * 1e6).round() as u64;
        let idx = truth
            .partition_point(|s| s.time_us < target_us)
            .min(truth.len() - 1);
        let mut b = truth[idx];
        if idx > 0 && target_us < b.time_us {
            let a = truth[idx - 1];
            let u = (target_us - a.time_us) as f64 / (b.time_us - a.time_us) as f64;
            b.x_m = a.x_m + (b.x_m - a.x_m) * u;
            b.y_m = a.y_m + (b.y_m - a.y_m) * u;
            // PhysicsWorld reports continuous, unwrapped yaw.
            b.heading_rad = a.heading_rad + (b.heading_rad - a.heading_rad) * u;
        }
        Some(b)
    };

    let mut max_loc_error_mm = 0.0_f64;
    let mut sum_loc_err_mm = 0.0_f64;
    let mut loc_count = 0usize;
    let mut max_heading_error_deg = 0.0_f64;
    let mut dsr_samples = 0usize;
    let mut dsr_accepted = 0usize;
    let mut dsr_out_of_field = 0usize;
    let mut dsr_max_residual_mm = 0.0_f64;
    let mut events = Vec::new();

    // General-purpose distance sensor mounts from SimRobotSpec & field half-extents.
    let sensors = robot_spec.map_or(&[][..], |s| s.sensors.as_slice());
    let mut distance_mounts = BTreeMap::new();
    let (field_hx, field_hy) = FieldRegistry::resolve(field_id)
        .map(|(_, f)| (f.half_extents_m[0] + 0.03, f.half_extents_m[1] + 0.03))
        .unwrap_or((1.81, 1.81));

    if let Ok(sessions) = log::parse(raw_log_bytes)
        && let Some(session) = sessions.last()
    {
        // Firmware indices follow registration order, which can differ from YAML order.
        for row in session.rows.iter().filter(|r| r.kind == "DISTANCE_PACKET") {
            if let (Some(index), Some(port)) = (row.num("index"), row.num("port"))
                && let Some(sensor) = sensors
                    .iter()
                    .find(|s| s.port == port as u8 && matches!(s.kind, SensorKind::Distance))
            {
                distance_mounts.insert(index as usize, sensor);
            }
        }
        let origin_s = session.origin * 0.001;
        for row in &session.rows {
            if row.kind == "EVENT" {
                events.push(RolloutEvent {
                    t_s: row.time,
                    source: row.text("source").to_owned(),
                    message: row
                        .fields
                        .get("message")
                        .or_else(|| row.fields.get("text"))
                        .cloned()
                        .unwrap_or_default(),
                });
            }

            let is_est = (row.kind == "ROBOT_POSE" && row.text("source") == "robot")
                || (row.kind == "LOCALIZATION_POSE"
                    && row.fields.get("source").map(String::as_str) == Some("estimate"));
            if is_est {
                if let (Some(t_s), Some(ex), Some(ey), Some(eh)) = (
                    row.time,
                    row.num("x_m"),
                    row.num("y_m"),
                    row.num("heading_rad"),
                ) && let Some(tr) = truth_at(t_s + origin_s)
                {
                    let err_mm = (ex - tr.x_m).hypot(ey - tr.y_m) * 1000.0;
                    max_loc_error_mm = max_loc_error_mm.max(err_mm);
                    sum_loc_err_mm += err_mm;
                    loc_count += 1;
                    let dh = ((eh - tr.heading_rad).to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
                    max_heading_error_deg = max_heading_error_deg.max(dh.abs());
                }
            } else if row.kind == "DISTANCE" {
                if let Some(raw_mm) = row.num("raw_mm")
                    && (20.0..=2000.0).contains(&raw_mm)
                {
                    dsr_samples += 1;
                }
            } else if row.kind == "LOCALIZATION_RANGE" {
                if let (Some(idx), Some(d_m)) = (row.num("index"), row.num("distance_m")) {
                    let st = row
                        .num("sample_ms")
                        .map(|ms| (ms + session.tracking_offset_ms.unwrap_or_default()) * 0.001)
                        .or_else(|| row.time.map(|t| t + origin_s));
                    if (0.02..=2.0).contains(&d_m)
                        && let (Some(st), Some(sensor)) = (st, distance_mounts.get(&(idx as usize)))
                        && let Some(tr) = truth_at(st)
                    {
                        let [mr, mf, _] = sensor.mount_m;
                        let myaw = sensor.mount_rpy_rad[2];
                        let (s, c) = tr.heading_rad.sin_cos();
                        let ox = tr.x_m + mr * c - mf * s;
                        let oy = tr.y_m + mr * s + mf * c;
                        let (bs, bc) = (tr.heading_rad + myaw).sin_cos();
                        let hx = ox - bs * d_m;
                        let hy = oy + bc * d_m;
                        if hx.abs() > field_hx || hy.abs() > field_hy {
                            dsr_out_of_field += 1;
                        }
                    }
                }
                if row.text("status") == "accepted" {
                    dsr_accepted += 1;
                    if let Some(res) = row.num("residual_m") {
                        dsr_max_residual_mm = dsr_max_residual_mm.max(res.abs() * 1000.0);
                    }
                }
            }
        }
    }

    let completed = completed_event.is_some() && stopped_event.is_none();
    let stop_reason = if let Some(s) = stopped_event {
        Some(s)
    } else if !completed {
        Some("Timed out before route completion".into())
    } else {
        None
    };

    let mean_loc_error_mm = if loc_count > 0 {
        sum_loc_err_mm / loc_count as f64
    } else {
        0.0
    };
    let final_pose = truth
        .last()
        .map(|t| [t.x_m, t.y_m, t.heading_rad.to_degrees()]);

    Ok(RolloutOutcome {
        seed,
        completed,
        duration_s,
        max_loc_error_mm,
        mean_loc_error_mm,
        max_heading_error_deg,
        max_step_jump_mm,
        max_slip_mps,
        yaw_reversals,
        collision_time_s,
        dsr_samples,
        dsr_accepted,
        dsr_out_of_field,
        dsr_max_residual_mm,
        final_pose,
        completed_event,
        events,
        score,
        log_path,
        stop_reason,
    })
}

fn build_rayon_pool(workers: usize) -> Result<rayon::ThreadPool, OptError> {
    let num_threads = if workers == 0 {
        std::thread::available_parallelism()
            .map(usize::from)
            .unwrap_or(4)
    } else {
        workers
    };
    rayon::ThreadPoolBuilder::new()
        .num_threads(num_threads)
        .build()
        .map_err(|e| OptError::Sim(format!("Failed to build Rayon thread pool: {e}")))
}

/// Run a batch sweep across multiple seeds concurrently using Rayon.
pub fn run_parallel_batch(cfg: &BatchRolloutConfig) -> Result<BatchReport, OptError> {
    if cfg.seeds.is_empty() {
        return Err(OptError::Sim(
            "BatchRolloutConfig.seeds must not be empty".into(),
        ));
    }

    let spec = SimRobotSpec::discover(&cfg.project_root).map_err(|e| OptError::Sim(e.to_string()))?;
    let binary = build_host_sim_binary(&cfg.project_root, cfg.rebuild)?;
    let pool = build_rayon_pool(cfg.workers)?;
    let empty_env = BTreeMap::new();

    let outcomes: Vec<RolloutOutcome> = pool.install(|| {
        cfg.seeds
            .par_iter()
            .map(|&seed| {
                let jitter = if cfg.pose_jitter_m > 0.0 || cfg.heading_jitter_rad > 0.0 {
                    Some(pose_jitter_for_seed(
                        seed,
                        cfg.pose_jitter_m,
                        cfg.heading_jitter_rad,
                    ))
                } else {
                    None
                };
                let req = SingleRolloutRequest {
                    binary: &binary,
                    project_root: &cfg.project_root,
                    field_id: &cfg.field_id,
                    route: &cfg.route,
                    duration_s: cfg.duration_s,
                    seed,
                    pose_jitter: jitter,
                    physics_params: None,
                    params_file: None,
                    save_log_path: None,
                    env_overrides: &empty_env,
                    robot_spec: Some(&spec),
                };
                run_single_rollout(&req)
            })
            .collect::<Result<Vec<_>, OptError>>()
    })?;

    Ok(summarize_batch(&outcomes, &cfg.field_id, &cfg.route))
}

fn summarize_batch(outcomes: &[RolloutOutcome], field_id: &str, route: &str) -> BatchReport {
    let total_runs = outcomes.len();
    let completed_runs = outcomes.iter().filter(|o| o.completed).count();
    let completion_rate = if total_runs > 0 {
        completed_runs as f64 / total_runs as f64
    } else {
        0.0
    };
    let mean_duration_s = if total_runs > 0 {
        outcomes.iter().map(|o| o.duration_s).sum::<f64>() / total_runs as f64
    } else {
        0.0
    };
    let mean_score = if total_runs > 0 {
        outcomes
            .iter()
            .map(|o| extract_competition_score(o.score.as_ref(), field_id, route))
            .sum::<f64>()
            / total_runs as f64
    } else {
        0.0
    };

    BatchReport {
        total_runs,
        completed_runs,
        completion_rate,
        mean_duration_s,
        mean_score,
        outcomes: outcomes.to_vec(),
    }
}

/// Expand `ParamAxis` grids and explicit candidate maps into concrete env-var maps.
pub fn expand_param_candidates(
    axes: &[ParamAxis],
    explicit: &[BTreeMap<String, String>],
) -> Vec<BTreeMap<String, String>> {
    let mut out = explicit.to_vec();
    if !axes.is_empty() {
        let mut grid: Vec<BTreeMap<String, String>> = vec![BTreeMap::new()];
        for axis in axes {
            let steps = axis.steps.max(1);
            let vals: Vec<f64> = if steps == 1 {
                vec![0.5 * (axis.min + axis.max)]
            } else {
                (0..steps)
                    .map(|i| axis.min + (axis.max - axis.min) * (i as f64 / (steps - 1) as f64))
                    .collect()
            };
            let mut next = Vec::with_capacity(grid.len() * vals.len());
            for base in &grid {
                for &v in &vals {
                    let mut m = base.clone();
                    m.insert(axis.env_var.clone(), format!("{v:.6}"));
                    next.push(m);
                }
            }
            grid = next;
        }
        out.extend(grid);
    }
    if out.is_empty() {
        out.push(BTreeMap::new());
    }
    out
}

/// Aggregate per-candidate outcomes across seeds and sort descending by objective.
pub fn rank_candidates(
    candidates: &[BTreeMap<String, String>],
    per_candidate_outcomes: Vec<Vec<RolloutOutcome>>,
    field_id: &str,
    route: &str,
) -> Vec<AutonCandidateEval> {
    let mut evals: Vec<AutonCandidateEval> = candidates
        .iter()
        .zip(per_candidate_outcomes)
        .enumerate()
        .map(|(candidate_index, (params, outcomes))| {
            let n = outcomes.len().max(1) as f64;
            let mean_objective = outcomes
                .iter()
                .map(|o| score_rollout_objective(o, field_id, route))
                .sum::<f64>()
                / n;
            let completion_rate = outcomes.iter().filter(|o| o.completed).count() as f64 / n;
            let mean_score = outcomes
                .iter()
                .map(|o| extract_competition_score(o.score.as_ref(), field_id, route))
                .sum::<f64>()
                / n;
            let mean_duration_s = outcomes.iter().map(|o| o.duration_s).sum::<f64>() / n;
            let mean_collision_time_s =
                outcomes.iter().map(|o| o.collision_time_s).sum::<f64>() / n;

            AutonCandidateEval {
                candidate_index,
                params: params.clone(),
                mean_objective,
                completion_rate,
                mean_score,
                mean_duration_s,
                mean_collision_time_s,
                outcomes,
            }
        })
        .collect();

    evals.sort_by(|a, b| {
        b.mean_objective
            .total_cmp(&a.mean_objective)
            .then_with(|| b.completion_rate.total_cmp(&a.completion_rate))
            .then_with(|| a.mean_duration_s.total_cmp(&b.mean_duration_s))
            .then_with(|| a.candidate_index.cmp(&b.candidate_index))
    });
    evals
}

/// Evaluate candidate parameter sets in parallel across `rayon` and rank by composite objective.
pub fn optimize_auton(cfg: &AutonOptConfig) -> Result<AutonOptReport, OptError> {
    if cfg.seeds.is_empty() {
        return Err(OptError::Sim(
            "AutonOptConfig.seeds must not be empty".into(),
        ));
    }

    let candidates = expand_param_candidates(&cfg.axes, &cfg.candidates);
    let spec = SimRobotSpec::discover(&cfg.project_root).map_err(|e| OptError::Sim(e.to_string()))?;
    let binary = build_host_sim_binary(&cfg.project_root, cfg.rebuild)?;
    let pool = build_rayon_pool(cfg.workers)?;

    let tasks: Vec<(usize, u64)> = (0..candidates.len())
        .flat_map(|c_idx| cfg.seeds.iter().map(move |&seed| (c_idx, seed)))
        .collect();
    let total_evaluations = tasks.len();

    let results: Vec<(usize, RolloutOutcome)> = pool.install(|| {
        tasks
            .par_iter()
            .map(|&(c_idx, seed)| {
                let jitter = if cfg.pose_jitter_m > 0.0 || cfg.heading_jitter_rad > 0.0 {
                    Some(pose_jitter_for_seed(
                        seed,
                        cfg.pose_jitter_m,
                        cfg.heading_jitter_rad,
                    ))
                } else {
                    None
                };
                let req = SingleRolloutRequest {
                    binary: &binary,
                    project_root: &cfg.project_root,
                    field_id: &cfg.field_id,
                    route: &cfg.route,
                    duration_s: cfg.duration_s,
                    seed,
                    pose_jitter: jitter,
                    physics_params: cfg.physics_params.as_ref(),
                    params_file: None,
                    save_log_path: None,
                    env_overrides: &candidates[c_idx],
                    robot_spec: Some(&spec),
                };
                let outcome = run_single_rollout(&req)?;
                Ok((c_idx, outcome))
            })
            .collect::<Result<Vec<_>, OptError>>()
    })?;

    let mut grouped = vec![Vec::with_capacity(cfg.seeds.len()); candidates.len()];
    for (c_idx, outcome) in results {
        grouped[c_idx].push(outcome);
    }

    let leaderboard = rank_candidates(&candidates, grouped, &cfg.field_id, &cfg.route);
    let best = leaderboard
        .first()
        .ok_or_else(|| OptError::Sim("No candidates evaluated".into()))?;

    Ok(AutonOptReport {
        best_params: best.params.clone(),
        best_objective: best.mean_objective,
        total_evaluations,
        leaderboard,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy_outcome(
        seed: u64,
        completed: bool,
        duration_s: f64,
        collision_time_s: f64,
        skills_score: i32,
    ) -> RolloutOutcome {
        RolloutOutcome {
            seed,
            completed,
            duration_s,
            max_loc_error_mm: 5.0,
            mean_loc_error_mm: 2.0,
            max_heading_error_deg: 1.0,
            max_step_jump_mm: 0.0,
            max_slip_mps: 0.1,
            yaw_reversals: 0,
            collision_time_s,
            dsr_samples: 0,
            dsr_accepted: 0,
            dsr_out_of_field: 0,
            dsr_max_residual_mm: 0.0,
            final_pose: None,
            completed_event: completed.then(|| "Completed route".into()),
            events: Vec::new(),
            score: Some(ScoreBreakdown {
                field_id: "override_skills".into(),
                mode: MatchMode::CodingSkills,
                skills_score,
                ..ScoreBreakdown::default()
            }),
            log_path: None,
            stop_reason: (!completed).then(|| "Timed out".into()),
        }
    }

    #[test]
    fn pose_jitter_is_deterministic_and_bounded() {
        let a = pose_jitter_for_seed(12345, 0.025, 0.05);
        let b = pose_jitter_for_seed(12345, 0.025, 0.05);
        let c = pose_jitter_for_seed(99999, 0.025, 0.05);
        assert_eq!(a, b);
        assert_ne!(a, c);
        assert!(a.0.abs() <= 0.025);
        assert!(a.1.abs() <= 0.025);
        assert!(a.2.abs() <= 0.05);
        assert_eq!(pose_jitter_for_seed(12345, 0.0, 0.0), (0.0, 0.0, 0.0));
    }

    #[test]
    fn objective_scoring_and_candidate_ranking() {
        let fast_high = dummy_outcome(1, true, 12.0, 0.0, 24);
        let slow_colliding = dummy_outcome(1, true, 18.0, 1.5, 24);
        let incomplete = dummy_outcome(1, false, 25.0, 0.0, 10);

        let obj_fast = score_rollout_objective(&fast_high, "override_skills", "skills");
        let obj_slow = score_rollout_objective(&slow_colliding, "override_skills", "skills");
        let obj_inc = score_rollout_objective(&incomplete, "override_skills", "skills");

        assert!((obj_fast - (240.0 + 100.0 - 12.0)).abs() < 1e-9);
        assert!((obj_slow - (240.0 + 100.0 - 18.0 - 30.0)).abs() < 1e-9);
        assert!((obj_inc - (100.0 - 25.0)).abs() < 1e-9);
        assert!(obj_fast > obj_slow && obj_slow > obj_inc);

        let candidates = expand_param_candidates(
            &[ParamAxis {
                env_var: "KP".into(),
                min: 1.0,
                max: 2.0,
                steps: 2,
            }],
            &[],
        );
        assert_eq!(candidates.len(), 2);
        let ranked = rank_candidates(
            &candidates,
            vec![vec![incomplete], vec![fast_high]],
            "override_skills",
            "skills",
        );
        assert_eq!(ranked[0].candidate_index, 1);
        assert_eq!(
            ranked[0].params.get("KP").map(String::as_str),
            Some("2.000000")
        );
    }
}
