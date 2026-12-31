use snapshot::Snapshot;

use super::*;

pub(super) struct Prepared {
    pub model: Snapshot,
    pub inputs: Inputs,
    pub env: BTreeMap<String, String>,
    pub params: Option<PhysicsParams>,
    pub metadata: Value,
}

impl Plan {
    pub(super) fn prepare(
        &mut self,
        job: &Job,
        profiles: Option<&Library>,
        binary: &Binary,
    ) -> Result<Prepared, RunError> {
        let mut model = Snapshot::capture(&job.root)?;
        check(&job.cancel)?;
        let catalog = if self.routes.iter().any(|r| r.binding.is_some()) {
            binary.catalog(&job.root, &job.cancel)?
        } else {
            Vec::new()
        };
        for route in &mut self.routes {
            route.resolve(model.game, &model.spec, &catalog)?;
        }
        binary.verify_project(&job.root)?;
        self.cfg.route.clone_from(&self.routes[0].label);
        self.cfg.field_id.clone_from(&self.routes[0].field);
        let settings = ozton_simulator::launch::Settings::from_environment();
        let mut env = BTreeMap::new();
        if self.draft.is_none() {
            for key in ["OZTON_SIM_ALLIANCE", "OZTON_SIM_START_POSE"] {
                if let Some(value) = settings.get(key) {
                    env.insert(key.into(), value.to_owned());
                }
            }
        }
        for key in [
            "OZTON_SIM_TIMING",
            "OZTON_SIM_SD_DIRECTORY",
            "OZTON_SIM_VERBOSE",
        ] {
            if let Some(value) = settings.get(key) {
                env.insert(key.into(), value.to_owned());
            }
        }
        if let Some(script) = settings
            .get("OZTON_SIM_CONTROLLER_SCRIPT")
            .filter(|s| !s.trim().is_empty())
        {
            env.insert(
                "OZTON_SIM_CONTROLLER_SCRIPT".into(),
                model.freeze_script(&job.root.join(script.trim()))?,
            );
        }
        env.insert(
            "OZTON_SIM_MODE".into(),
            self.cfg
                .mode
                .clone()
                .or_else(|| settings.get("OZTON_SIM_MODE").map(str::to_owned))
                .unwrap_or_else(|| "auton".into()),
        );
        if let Some(timing) = self.cfg.timing {
            env.insert("OZTON_SIM_TIMING".into(), serde_json::to_string(&timing)?);
        }
        let inputs = Inputs::load(
            &job.root,
            model.game,
            profiles,
            self.routes.iter().map(|r| &r.label),
            |key| env.get(key).cloned(),
        )?;
        let (params, physics) = physics::resolve(self, &model.spec, &settings)?;
        if let Some(config) = self.uncertainty
            && (model.spec.components.wheels.values().any(|wheel| {
                !(wheel.foam_grip_scale.unwrap_or(1.) * config.grip_scale[1]).is_finite()
            }) || model.spec.components.imus.values().any(|imu| {
                let baseline = imu.scale_error.unwrap_or_default();
                config.imu_scale_error.iter().any(|error| {
                    let gain = (1. + baseline).mul_add(*error, baseline);
                    !gain.is_finite() || gain <= -1.
                })
            }))
        {
            return Err(RunError::Sim(
                "Uncertainty range is invalid for the resolved physics".into(),
            ));
        }
        let timing = match inputs.mode {
            RunMode::Match(timing) => Some(timing),
            _ => None,
        };
        let metadata = json!({
            "executable_sha256":binary.sha256, "host_features":binary.features,
            "model_sha256":model.hashes, "game":inputs.game, "goals":inputs.goals,
            "behaviors":inputs.profiles,"routes":self.routes,"mode":env["OZTON_SIM_MODE"],
            "timing":timing,"duration_s":self.cfg.duration_s, "seeds":self.cfg.seeds,
            "pose_jitter_m":self.cfg.pose_jitter_m, "heading_jitter_rad":self.cfg.heading_jitter_rad,
            "candidates":self.candidates,"physics":physics,"uncertainty":self.uncertainty,
            "start_pose_default":env.get("OZTON_SIM_START_POSE"),"alliance_default":env.get("OZTON_SIM_ALLIANCE"),
            "draft_start":self.draft.map(|(_,s)|json!({"pose":s.pose,"alliance":s.alliance}))
        });
        Ok(Prepared {
            params: (self.uncertainty.is_some() || params != model.spec.physics).then_some(params),
            model,
            inputs,
            env,
            metadata,
        })
    }
}
