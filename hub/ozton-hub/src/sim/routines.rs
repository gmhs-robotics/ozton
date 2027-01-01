use jobs::{Choice, Route};
use ozton_simulator::MatchMode;

use super::*;

pub(super) enum BuildResult {
    Demo(PathBuf),
    Project {
        build: Arc<PreparedBinary>,
        discover: bool,
    },
}

impl Sim {
    pub fn refresh_routes(&mut self, root: Option<&Path>) {
        if self.routes_root.as_deref() != root {
            self.force_refresh_routes(root);
        }
    }

    pub fn force_refresh_routes(&mut self, root: Option<&Path>) {
        if self.bridge.is_some() {
            // The running robot and its recording retain the original setup.
            return;
        }
        // Discard the receiver before any fallible read of the new project.
        self.build = None;
        self.catalog = None;
        let changed = self.routes_root.as_deref() != root;
        self.routes_root = root.map(Path::to_owned);
        if changed {
            self.route = "default".into();
            self.load_plan = Default::default();
            self.field_settings = Default::default();
            self.behaviors = Default::default();
            self.sd_card = SdCard::Project;
            self.practice = Default::default();
            self.last_error = None;
        }
        let Some(root) = root else { return };
        let game = match ProjectGame::read(root) {
            Ok(game) => game,
            Err(e) => {
                self.last_error = Some(e.to_string());
                return;
            }
        };
        if changed || self.game != game {
            self.game = game;

            self.practice.alliance = Some("blue");
            self.practice.side = Some("right");
            self.select_event(MatchMode::HeadToHead);
        }
        self.practice.starts.clear();
        match SimRobotSpec::discover(root) {
            Ok(spec) => {
                self.practice.project_fidelity = spec.physics.fidelity;
                self.practice.starts = spec
                    .start_poses
                    .into_iter()
                    .map(|(name, sp)| (name, [sp.x_m, sp.y_m, sp.heading_rad]))
                    .collect();
                if self
                    .practice
                    .placement
                    .as_ref()
                    .is_some_and(|key| !self.practice.starts.contains_key(key))
                {
                    self.practice.placement = None;
                }
            }
            Err(e) => self.last_error = Some(e.to_string()),
        }
    }

    pub(super) fn needs_routine(&self) -> bool {
        self.mode == SimMode::Autonomous
            || (self.mode == SimMode::Match && self.practice.timing.autonomous_s > 0)
    }

    pub(super) fn selection(&self) -> Route {
        Route {
            label: self.route.clone(),
            field: self.layout_id.into(),
            placement: self.placement().map(str::to_owned),
            pose: self.launch_start().pose,
            binding: self.needs_routine().then(|| Choice {
                setup: self.practice.setup.unwrap_or("auto").into(),
                alliance: self.practice.alliance.unwrap_or("blue").into(),
                side: self.practice.side.unwrap_or("right").into(),
            }),
        }
    }

    pub(super) fn finish_build(
        &mut self,
        result: BuildResult,
        root: Option<&Path>,
        profiles: &ozton_simulator::behavior::Library,
    ) -> Result<&'static str, crate::HubError> {
        let root = root.ok_or("Project closed during simulation build")?;
        match result {
            BuildResult::Demo(path) => {
                self.host_features = None;
                self.spawn_binary(root, &path, profiles)?;
            }
            BuildResult::Project { build, discover } => {
                build.binary.verify_project(root)?;
                self.host_features = Some(build.binary.features.clone());
                if let Some(label) =
                    Routine::sole_label(&build.routes).filter(|_| self.route == "default")
                {
                    self.select_route(label);
                }
                self.catalog = Some(build.routes.clone());
                if discover || !self.routine_ready() {
                    return Ok("Simulation build ready");
                }
                self.spawn_binary(root, &build.binary.path, profiles)?;
                self.active_binary = Some(build);
            }
        }
        Ok("Simulation started")
    }

    pub(super) fn routine_ready(&self) -> bool {
        !self.needs_routine()
            || self.catalog.as_ref().is_some_and(|entries| {
                self.game
                    .layout(self.layout_id)
                    .is_ok_and(|layout| self.selection().supported(layout.mode, entries))
            })
    }

    pub(super) fn routine_controls(&mut self, ui: &mut Form, id: u64, enabled: bool) {
        ui.command_button(
            enabled,
            false,
            if self.catalog.is_some() {
                "Rebuild simulation"
            } else {
                "Build simulation"
            },
            field_control::session(id, SimulationCommand::Discover),
        );
        if !self.needs_routine() {
            return;
        }
        if let Some(entries) = &self.catalog {
            let labels: std::collections::BTreeSet<_> =
                entries.iter().map(|e| e.label.clone()).collect();
            if labels.is_empty() {
                ui.colored_label(
                    ui.p.red,
                    "No compiled routines. Driver practice is available.",
                );
            } else {
                ui.select(
                    "Routine",
                    &mut self.route,
                    labels.into_iter().map(|name| (name.clone(), name)),
                );
            }
        } else {
            ui.weak("Build the simulation to load autonomous routes.");
        }
        ui.weak("Setup");
        ui.segmented(|ui| {
            ui.seg(&mut self.practice.setup, None, "Auto");
            ui.seg(&mut self.practice.setup, Some("match"), "Match");
            ui.seg(&mut self.practice.setup, Some("skills"), "Skills");
        });
        ui.weak("Side");
        ui.segmented(|ui| {
            ui.seg(&mut self.practice.side, Some("left"), "Left");
            ui.seg(&mut self.practice.side, Some("right"), "Right");
        });
        if let Some(entries) = &self.catalog {
            if let Ok(layout) = self.game.layout(self.layout_id) {
                if !self.selection().supported(layout.mode, entries) {
                    ui.colored_label(
                        ui.p.red,
                        "Choose a supported routine, setup, alliance and side.",
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn event_changes_leave_callback_and_placement_alone() {
        let mut sim = Sim::default();
        sim.select_route("Blue Tower");
        sim.practice.placement = Some("Blue Carry".into());
        sim.select_event(MatchMode::DriverSkills);
        assert_eq!(sim.route, "Blue Tower");
        assert_eq!(sim.practice.placement.as_deref(), Some("Blue Carry"));
        assert!(!sim.needs_routine());
        sim.select_event(MatchMode::CodingSkills);
        assert!(sim.needs_routine());
        assert_eq!(sim.route, "Blue Tower");
    }

    #[test]
    fn project_switch_discards_queued_discovery_even_on_invalid_project() {
        let mut sim = Sim::default();
        let (tx, rx) = mpsc::channel();
        let cancel = CancellationToken::new();
        sim.build = Some(SimBuild {
            cancel: cancel.clone().drop_guard(),
            rx,
            progress: BuildProgress::default(),
        });
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("Cargo.toml"), "{").unwrap();
        sim.refresh_routes(Some(dir.path()));
        assert!(cancel.is_cancelled());
        assert!(tx.send(SimBuildMessage::Line("stale".into())).is_err());
        assert!(sim.catalog.is_none());
    }

    #[test]
    fn explicit_pose_launch_preserves_the_selected_callback_and_start() {
        let mut sim = Sim::default();
        sim.select_event(MatchMode::HeadToHead);
        sim.select_route("Blue Tower");
        sim.practice.placement = Some("Renamed start".into());
        assert!(sim.set_start_pose(0.8, 0.6, 0.));
        let mut route = sim.selection();
        let spec = serde_json::from_value(serde_json::json!({
            "name":"fixture",
            "start_poses":{"Renamed start":{"x_m":1., "y_m":1., "heading_rad":1.}}
        }))
        .unwrap();
        let entry = Routine {
            label: "Blue Tower".into(),
            binding: Choice {
                setup: "match".into(),
                alliance: "blue".into(),
                side: "right".into(),
            },
        };
        route.resolve(sim.game, &spec, &[entry]).unwrap();
        let mut settings = ozton_simulator::launch::Settings::default();
        route.configure(&mut settings);
        assert_eq!(settings.get("OZTON_SIM_WAIT_FOR_ROUTE"), Some("1"));
        assert_eq!(settings.get("OZTON_SIM_START_POSE"), Some("0.8,0.6,0"));
        assert_eq!(settings.get("OZTON_SIM_FIELD"), Some("empty"));
        assert_eq!(settings.get("OZTON_SIM_PLACEMENT"), Some("Renamed start"));
    }

    #[test]
    fn automatic_placement_tracks_the_routine_until_the_operator_selects_a_start() {
        let mut sim = Sim::default();
        sim.mode = SimMode::Autonomous;
        sim.practice.starts.insert("default".into(), [0.; 3]);
        sim.practice
            .starts
            .insert("Blue Tower".into(), [1., 0.1, 1.57]);
        sim.select_route("Blue Tower");
        assert_eq!(sim.selection().placement.as_deref(), Some("Blue Tower"));
        assert_eq!(sim.start_pose(), [1., 0.1, 1.57]);
        sim.select_route("Other");
        assert_eq!(sim.selection().placement.as_deref(), Some("default"));
        sim.practice.placement = Some("default".into());
        sim.select_route("Blue Tower");
        assert_eq!(sim.selection().placement.as_deref(), Some("default"));
        assert_eq!(sim.start_pose(), [0.; 3]);
    }
}
