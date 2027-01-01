//! A callback selects code. A named start supplies pose and preload independently.
use ozton_simulator::{MatchMode, games::ProjectGame, launch::Settings};

use super::*;

impl Choice {
    fn resolve_setup(&mut self, mode: MatchMode) {
        if self.setup == "auto" {
            self.setup = match mode {
                MatchMode::DriverSkills | MatchMode::CodingSkills => "skills",
                _ => "match",
            }
            .into();
        }
    }
}

pub(in crate::batch) fn hold_for_route(settings: &mut Settings) {
    settings.set("OZTON_SIM_WAIT_FOR_ROUTE", "1");
    settings.remove("OZTON_SIM_SPRINT");
    settings.set("OZTON_SIM_SPEED", "realtime");
}

impl Route {
    pub fn supported(&self, mode: MatchMode, catalog: &[Routine]) -> bool {
        let Some(mut choice) = self.binding.clone() else {
            return true;
        };
        choice.resolve_setup(mode);
        catalog
            .iter()
            .any(|entry| entry.label == self.label && entry.binding == choice)
    }

    pub fn resolve(
        &mut self,
        game: ProjectGame,
        spec: &SimRobotSpec,
        catalog: &[Routine],
    ) -> Result<(), RunError> {
        if self.binding.is_some() && self.label.is_empty() {
            self.label = Routine::sole_label(catalog)
                .ok_or_else(|| {
                    RunError::Sim("Select one compiled callback from sim_routes".into())
                })?
                .into();
        }
        if let Some(name) = &self.placement
            && !spec.start_poses.contains_key(name)
        {
            return Err(RunError::Sim(format!("Unknown start placement {name:?}")));
        }
        // An exact legacy key can supply a default, but never change a callback.
        if self.binding.is_some()
            && self.placement.is_none()
            && self.pose.is_none()
            && spec.start_poses.contains_key(&self.label)
        {
            self.placement = Some(self.label.clone());
        }
        let start = self
            .placement
            .as_ref()
            .and_then(|key| spec.start_poses.get(key));
        let default = start
            .or_else(|| spec.start_poses.get(&self.label))
            .and_then(|s| s.field_id.as_deref());
        let layout = game.resolve(&self.label, Some(&self.field), default)?;
        self.field = layout.id.into();
        let supported = self.supported(layout.mode, catalog);
        if let Some(choice) = &mut self.binding {
            choice.resolve_setup(layout.mode);
            if !supported {
                return Err(RunError::Sim(format!(
                    "Unsupported routine {:?} for {} / {} / {}. Check the compiled routines.",
                    self.label, choice.setup, choice.alliance, choice.side
                )));
            }
            if start.is_none() && self.pose.is_none() {
                return Err(RunError::Sim(format!(
                    "Select a placement or supply start_pose for {:?}",
                    self.label
                )));
            }
        }
        if self.pose.is_none() {
            self.pose = start.map(|s| [s.x_m, s.y_m, s.heading_rad]);
        }
        if let Some([x, y, h]) = self.pose {
            let [width, height] = game.half_extents_m();
            if !x.is_finite()
                || !y.is_finite()
                || !h.is_finite()
                || x.abs() > width
                || y.abs() > height
            {
                return Err(RunError::Sim(
                    "Start pose must be finite and inside the field".into(),
                ));
            }
        }
        Ok(())
    }

    pub fn configure(&self, settings: &mut Settings) {
        settings.remove("OZTON_SIM_WAIT_FOR_ROUTE");
        settings.set("OZTON_SIM_FIELD", &self.field);
        settings.set("OZTON_SIM_ROUTE", &self.label);
        if let Some([x, y, h]) = self.pose {
            settings.set("OZTON_SIM_START_POSE", format!("{x},{y},{h}"));
        }
        if self.placement.is_some() || self.binding.is_some() {
            settings.set(
                "OZTON_SIM_PLACEMENT",
                self.placement.as_deref().unwrap_or_default(),
            );
        }
        if let Some(binding) = &self.binding {
            settings.set("OZTON_SIM_ALLIANCE", &binding.alliance);
            hold_for_route(settings);
        }
    }
}
