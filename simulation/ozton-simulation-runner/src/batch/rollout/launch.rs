//! Isolate launch inputs and optional artifacts for one rollout.
use super::*;

pub(super) struct Launch {
    pub cmd: Command,
    pub field: String,
    pub trace: Option<PathBuf>,
}

fn build_settings(
    req: &SingleRolloutRequest<'_>,
    profiles: &Library,
    socket_dir: &Path,
    draft_start: Option<ozton_simulator::launch::Start>,
    project_card: Option<&Path>,
    monitor: Option<&jobs::live::Monitor<'_>>,
    duration_s: f64,
) -> Result<(ozton_simulator::launch::Settings, Option<PathBuf>), RunError> {
    let socket_path = socket_dir.join("ipc.sock");
    let params_file_path: Option<PathBuf> = if let Some(p) = req.params_file {
        Some(p.to_path_buf())
    } else if let Some(params) = req.physics_params {
        let tmp_params = socket_dir.join("params.json");
        use ozton_simulator::launch::SimLaunchOverrides;
        let perturbation = match monitor.and_then(|m| m.trial) {
            Some(crate::Trial {
                condition: crate::Condition::Perturbed(sample),
                ..
            }) => Some(sample),
            _ => None,
        };
        crate::save_physics_params(
            &tmp_params,
            &SimLaunchOverrides {
                physics: *params,
                perturbation,
            },
        )?;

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
    if monitor.is_some() {
        settings.remove(ozton_simulator::launch::PHYSICS_THREADS_SETTING);
    }
    // Parallel rollouts must never race to create the same firmware log.
    if let Some(root) = project_card {
        if settings.get("OZTON_SIM_SD_DIRECTORY").is_none() {
            settings.mount_project_sd(root)?;
        }
    } else {
        settings.remove("OZTON_SIM_SD_DIRECTORY");
    }
    Ok((settings, assigned.then_some(trace)))
}

#[allow(clippy::too_many_arguments)]
pub(super) fn prepare(
    req: &SingleRolloutRequest<'_>,
    profiles: &Library,
    socket_dir: &Path,
    draft_start: Option<ozton_simulator::launch::Start>,
    project_card: Option<&Path>,
    monitor: Option<&jobs::live::Monitor<'_>>,
    bound: bool,
    duration_s: f64,
) -> Result<Launch, RunError> {
    let (mut settings, trace) = build_settings(
        req,
        profiles,
        socket_dir,
        draft_start,
        project_card,
        monitor,
        duration_s,
    )?;
    let mut cmd = Command::new(req.binary);
    if let Some(m) = monitor {
        jobs::check(m.cancel)?;
        m.route.configure(&mut settings);
        for (key, _) in std::env::vars_os() {
            if key.to_string_lossy().starts_with("OZTON_PARAM_") {
                cmd.env_remove(key);
            }
        }
        cmd.envs(m.parameters);
    }
    if bound && monitor.is_none() {
        jobs::hold_for_route(&mut settings);
    }
    settings.configure_child(&mut cmd)?;
    cmd.stdout(Stdio::null());
    cmd.current_dir(req.project_root);
    // A recorded run needs the firmware's own diagnostics if it terminates
    // before the last telemetry frame. Keep parallel workers quiet.
    if req.save_log_path.is_none() {
        cmd.stderr(Stdio::null());
    }

    Ok(Launch {
        cmd,
        field: settings
            .get("OZTON_SIM_FIELD")
            .unwrap_or(req.field_id)
            .into(),
        trace,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_run_mounts_project_sd_while_isolated_workers_strip_it() {
        let project = tempfile::tempdir().unwrap();
        let socket_dir = tempfile::tempdir().unwrap();
        let log_path = project.path().join("runs/sim-1.log");
        let binary = project.path().join("robot");
        let profiles = Library::default();
        let physics_threads = ozton_simulator::launch::PHYSICS_THREADS_SETTING;
        let env = BTreeMap::from([(physics_threads.into(), "2".into())]);
        let req = SingleRolloutRequest {
            binary: &binary,
            project_root: project.path(),
            field_id: "empty",
            route: "default",
            duration_s: 5.0,
            seed: 42,
            pose_jitter: None,
            physics_params: None,
            params_file: None,
            save_log_path: Some(&log_path),
            env_overrides: &env,
            robot_spec: None,
        };
        let (single, _) = build_settings(
            &req,
            &profiles,
            socket_dir.path(),
            None,
            Some(project.path()),
            None,
            5.0,
        )
        .unwrap();
        let expected_sd = std::path::absolute(project.path().join("sd")).unwrap();
        assert_eq!(single.get("OZTON_SIM_SD_DIRECTORY"), expected_sd.to_str());
        assert!(expected_sd.is_dir());
        assert_eq!(single.get("OZTON_SIM_SCENE"), Some("1"));
        assert_eq!(single.get("OZTON_SIM_DISPLAY"), Some("1"));
        assert_eq!(single.get(physics_threads), Some("2"));

        let isolated_project = tempfile::tempdir().unwrap();
        let mut override_env = BTreeMap::new();
        override_env.insert(
            "OZTON_SIM_SD_DIRECTORY".into(),
            isolated_project.path().join("sd").display().to_string(),
        );
        override_env.insert("OZTON_SIM_DISPLAY".into(), "0".into());
        override_env.insert(physics_threads.into(), "4".into());
        let cancel = ozton_analysis::deploy::CancellationToken::new();
        let route = jobs::Route {
            label: "default".into(),
            field: "empty".into(),
            placement: None,
            binding: None,
            pose: None,
        };
        let monitor = jobs::live::Monitor {
            cancel: &cancel,
            trial: None,
            route: &route,
            parameters: &env,
            sample: &|_, _| false,
        };
        let batch_req = SingleRolloutRequest {
            project_root: isolated_project.path(),
            save_log_path: None,
            env_overrides: &override_env,
            ..req
        };
        let (isolated, _) = build_settings(
            &batch_req,
            &profiles,
            socket_dir.path(),
            None,
            None,
            Some(&monitor),
            5.0,
        )
        .unwrap();
        assert_eq!(isolated.get("OZTON_SIM_SD_DIRECTORY"), None);
        assert!(!isolated_project.path().join("sd").exists());
        assert_eq!(isolated.get("OZTON_SIM_SCENE"), Some("0"));
        assert_eq!(isolated.get("OZTON_SIM_DISPLAY"), Some("0"));
        assert_eq!(isolated.get(physics_threads), None);
    }
}
