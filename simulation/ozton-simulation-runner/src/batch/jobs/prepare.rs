use super::*;

// Avoid concurrent Cargo invocations building and replacing the same executable
// between artifact discovery and pinning. Cargo still owns its target lock.
static BUILD: Mutex<()> = Mutex::new(());

pub(super) struct Binary {
    _dir: tempfile::TempDir,
    pub path: PathBuf,
    pub features: crate::HostFeatures,
}

pub(super) fn build(root: &Path, cancel: &CancellationToken) -> Result<Binary, RunError> {
    let _guard = loop {
        check(cancel)?;
        match BUILD.try_lock() {
            Ok(guard) => break guard,
            Err(std::sync::TryLockError::WouldBlock) => {
                std::thread::sleep(Duration::from_millis(25))
            }
            Err(_) => return Err(RunError::Sim("Simulation builder unavailable".into())),
        }
    };
    let (binary, features) = crate::build_host_with_features(root, Some(cancel.clone()), |_| {})?;
    let dir = tempfile::Builder::new()
        .prefix("job-")
        .tempdir_in(root.join(".ozton/sim-target"))?;
    let pinned = dir.path().join(
        binary
            .file_name()
            .ok_or_else(|| RunError::Sim("Missing binary name".into()))?,
    );
    std::fs::hard_link(&binary, &pinned)
        .or_else(|_| std::fs::copy(&binary, &pinned).map(|_| ()))?;
    Ok(Binary {
        _dir: dir,
        path: pinned,
        features,
    })
}

impl Plan {
    /// CAD compilation and project IO happen after acknowledgement.
    pub(super) fn prepare(&mut self, root: &Path) -> Result<SimRobotSpec, RunError> {
        let spec = SimRobotSpec::discover(root).map_err(|e| RunError::Sim(e.to_string()))?;
        let game = ozton_simulator::games::ProjectGame::read(root)?;
        for route in &mut self.routes {
            let default = spec
                .start_poses
                .get(&route.label)
                .and_then(|s| s.field_id.as_deref());
            let layout = game.resolve(&route.label, Some(&route.field), default)?;
            route.field = layout.id.into();
            if let Some(binding) = &mut route.binding
                && binding.setup == "auto"
            {
                let setup = match layout.mode {
                    ozton_simulator::MatchMode::DriverSkills
                    | ozton_simulator::MatchMode::CodingSkills => "skills",
                    _ => "match",
                };
                binding.setup = setup.into();
            }
        }
        self.cfg.field_id.clone_from(&self.routes[0].field);
        if let Some(overrides) = self.physics_overrides.take() {
            let mut physics = json!(spec.physics);
            for (key, v) in overrides {
                if physics.get(&key).is_none() {
                    return Err(RunError::Sim(format!("Unknown physics parameter {key}")));
                }
                physics[key] = v;
            }
            let p: PhysicsParams = serde_json::from_value(physics)?;
            if p.mass_kg <= 0.
                || p.inertia_diag_kg_m2.iter().any(|&x| x <= 0.)
                || !(0. < p.transmission_efficiency && p.transmission_efficiency <= 1.)
                || !(0. ..=1.).contains(&p.restitution)
                || [
                    p.roller_resistance,
                    p.roller_viscous_drag,
                    p.rolling_resistance_coeff,
                    p.viscous_lin_drag,
                    p.viscous_yaw_drag,
                    p.contact_scrub_radius_m,
                    p.bearing_stiction_nm,
                    p.shaft_inertia_kg_m2,
                    p.imu_gyro_noise_dps,
                    p.distance_noise_m,
                ]
                .iter()
                .any(|&n| n < 0.)
                || p.motor_torque_scale <= 0.
                || p.motor_speed_scale <= 0.
            {
                return Err(RunError::Sim("Invalid simulation physics parameter".into()));
            }
            self.physics = Some(p);
        }
        Ok(spec)
    }
}
