//! Isolate launch inputs and optional artifacts for one rollout.
use super::*;

pub(super) struct Launch {
    pub cmd: Command,
    pub output: ozton_simulator::launch::Output,
    pub field: String,
    pub trace: Option<PathBuf>,
}

pub(super) fn prepare(
    req: &SingleRolloutRequest<'_>,
    profiles: &Library,
    socket_dir: &Path,
    draft_start: Option<ozton_simulator::launch::Start>,
    project_card: Option<&Path>,
    monitor: Option<&jobs::live::Monitor<'_>>,
    duration_s: f64,
) -> Result<Launch, RunError> {
    let socket_path = socket_dir.join("ipc.sock");
    let params_file_path: Option<PathBuf> = if let Some(p) = req.params_file {
        Some(p.to_path_buf())
    } else if let Some(params) = req.physics_params {
        let tmp_params = socket_dir.join("params.json");
        crate::save_physics_params(&tmp_params, params)?;

        Some(tmp_params)
    } else {
        None
    };

    let assigned = !profiles.assigned(req.route).is_empty();
    let trace = req
        .save_log_path
        .map(Trace::path)
        .unwrap_or_else(|| socket_dir.join("behavior.jsonl"));
    let mut settings = if monitor.is_some() {
        ozton_simulator::launch::Settings::default()
    } else {
        ozton_simulator::launch::Settings::from_environment()
    };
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

    if let Some(start) = draft_start {
        settings.set_start(start);
    }
    if let Some((dx, dy, dh)) = req.pose_jitter {
        settings.set("OZTON_SIM_POSE_JITTER", format!("{dx},{dy},{dh}"));
    }
    if let Some(p) = &params_file_path {
        settings.set("OZTON_SIM_PARAMS_FILE", p.to_string_lossy());
    }
    for (k, v) in req.env_overrides {
        settings.set(k, v);
    }
    // Parallel rollouts must never race to create the same firmware log.
    if let Some(root) = project_card {
        if settings.get("OZTON_SIM_SD_DIRECTORY").is_none() {
            settings.mount_project_sd(root)?;
        }
    } else {
        settings.remove("OZTON_SIM_SD_DIRECTORY");
    }
    let mut cmd = Command::new(req.binary);
    if let Some(m) = monitor {
        jobs::check(m.cancel)?;
        m.route.configure(&mut settings, &mut cmd);
        for (key, _) in std::env::vars_os() {
            if key.to_string_lossy().starts_with("OZTON_PARAM_") {
                cmd.env_remove(key);
            }
        }
        cmd.envs(m.parameters);
    }
    settings.configure_child(&mut cmd)?;
    let output = ozton_simulator::launch::Output::redirect(&mut cmd)?;
    cmd.current_dir(req.project_root);
    // A recorded run needs the firmware's own diagnostics if it terminates
    // before the last telemetry frame. Keep parallel workers quiet.
    if req.save_log_path.is_none() {
        cmd.stderr(Stdio::null());
    }

    Ok(Launch {
        cmd,
        output,
        field: settings
            .get("OZTON_SIM_FIELD")
            .unwrap_or(req.field_id)
            .into(),
        trace: assigned.then_some(trace),
    })
}
