//! Shared CAD assets and per-session field geometry.
mod robot;

use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    rc::Rc,
    sync::{Arc, Weak},
};

use ozton_analysis::project::{Config, Project};
use ozton_simulator::{games::ProjectGame, SimRobotSpec};
use robot::{RobotAsset, RobotCache, RobotLoad};

use crate::{app::feedback::Feedback, log, models};

#[derive(Default)]
pub(crate) struct Geometry {
    key: String,
    pub cfg: Config,
    pub game: ProjectGame,
    pub assets: Option<Arc<models::Assets>>,
    robot: Option<Rc<RobotAsset>>,
}

impl Geometry {
    pub fn revision(&self) -> (&str, bool) {
        (&self.key, self.robot().is_some())
    }
    pub fn robot(&self) -> Option<&models::RobotModel> {
        self.robot.as_deref()?.model()
    }

    pub fn shared_robot(&self) -> Option<Arc<models::RobotModel>> {
        self.robot.as_deref()?.shared()
    }

    /// Pose changes reuse the existing mesh. Avoid moving the viewport
    /// under the pointer by opening a background job bar for each edit.
    pub fn initial_robot_load(&self) -> bool {
        self.robot_loading()
            && self
                .robot
                .as_deref()
                .and_then(RobotAsset::reuse_source)
                .is_none()
    }

    pub fn robot_loading(&self) -> bool {
        self.robot.as_deref().is_some_and(RobotAsset::loading)
    }
}

#[derive(Default)]
pub(crate) struct Cache {
    fields: HashMap<String, Weak<models::Assets>>,
    robots: RobotCache,
}

impl Cache {
    pub fn prune(&mut self) {
        self.fields.retain(|_, asset| asset.strong_count() > 0);
    }

    pub fn poll(&mut self, feedback: &mut Feedback) {
        self.robots.poll(feedback);
    }

    pub fn prepare_camera_field(
        &mut self,
        geometry: &mut Geometry,
        game: ProjectGame,
        feedback: &mut Feedback,
    ) {
        if geometry.key.is_empty() || geometry.game != game {
            geometry.game = game;
            let map = crate::field_map::field_map();
            geometry.key = format!("{}/{}", map.identity.id, map.identity.revision);
            let span = 2.0 * map.gps.inner_wall_m;
            geometry.cfg = Config {
                width_m: span,
                length_m: span,
                ..Config::default()
            };
            geometry.assets = self.field(game, &geometry.cfg, None, feedback);
        }
    }

    fn field(
        &mut self,
        game: ProjectGame,
        cfg: &Config,
        directory: Option<&Path>,
        feedback: &mut Feedback,
    ) -> Option<Arc<models::Assets>> {
        let key = format!(
            "{}|{directory:?}|{}|{}|{}|{}",
            game.id(),
            cfg.width_m,
            cfg.length_m,
            cfg.game_fixtures,
            cfg.initial_objects
        );
        cached(&mut self.fields, key, || {
            load_field(game, cfg, directory, feedback)
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn prepare(
        &mut self,
        geometry: &mut Geometry,
        root: &Path,
        project: Option<&Project>,
        spec: Option<&SimRobotSpec>,
        spec_revision: u64,
        replay_joints: bool,
        recording: Option<(usize, &log::Session)>,
        feedback: &mut Feedback,
    ) {
        let scene = project.map(|p| &p.scene);
        let simulation_joints = project
            .filter(|_| replay_joints && spec.is_some())
            .map(|p| &p.simulation_replay_joints);
        let key = format!(
            "{root:?}|{:?}|{scene:?}|{simulation_joints:?}|{spec_revision}|{}|{:?}",
            project.map(|p| p.game.id()),
            spec.is_some(),
            recording.map(|(index, session)| (index, std::ptr::from_ref(session))),
        );
        if geometry.key == key {
            return;
        }
        geometry.key = key;
        let mut cfg = scene.cloned().unwrap_or_default();
        let recorded = recording.and_then(|(_, s)| crate::sim_events::recorded_game_id(s));
        let registered = recorded.as_deref().and_then(ProjectGame::find);
        let game = registered
            .or_else(|| project.map(|p| p.game))
            .unwrap_or_default();
        geometry.game = game;
        if recorded.is_some() && registered.is_none() {
            // Unknown piece codes must never pick up another game's meshes.
            cfg.game_fixtures = false;
            cfg.initial_objects = false;
        }
        [cfg.width_m, cfg.length_m] = game.half_extents_m().map(|v| (2. * v) as f32);
        let dir = cfg
            .asset_dir
            .as_ref()
            .map(|p| root.join(p))
            .or_else(|| std::env::var_os("OZTON_HUB_ASSETS").map(PathBuf::from));
        geometry.assets = self.field(game, &cfg, dir.as_deref(), feedback);

        let sim_path = spec
            .and_then(|s| s.cad.as_ref())
            .map(|cad| root.join(&cad.glb_path));
        let robot_key = format!(
            "{root:?}|{spec_revision}|{sim_path:?}|{simulation_joints:?}|{}|{}",
            cfg.robot_center_right_m, cfg.robot_center_forward_m,
        );
        geometry.robot = self.robots.get(robot_key, || match (spec, sim_path) {
            (Some(spec), Some(path)) => Some(RobotLoad {
                spec: Box::new(spec.clone()),
                previous: geometry.robot.as_deref().and_then(RobotAsset::reuse_source),
                path,
                joints: simulation_joints.cloned(),
            }),
            _ => None,
        });
        geometry.cfg = cfg;
    }
}

fn cached<T>(
    items: &mut HashMap<String, Weak<T>>,
    key: String,
    load: impl FnOnce() -> Option<T>,
) -> Option<Arc<T>> {
    if let Some(value) = items.get(&key).and_then(Weak::upgrade) {
        return Some(value);
    }
    let value = Arc::new(load()?);
    items.insert(key, Arc::downgrade(&value));
    Some(value)
}

fn load_field(
    game: ProjectGame,
    cfg: &Config,
    directory: Option<&Path>,
    feedback: &mut Feedback,
) -> Option<models::Assets> {
    if ![cfg.width_m, cfg.length_m]
        .iter()
        .all(|size| size.is_finite() && *size > 0.0)
    {
        feedback.error("CAD field dimensions must be positive and finite".into());
        return None;
    }
    if let Some(directory) = directory {
        match models::Assets::load(
            game,
            directory,
            cfg.width_m,
            cfg.length_m,
            cfg.game_fixtures,
        ) {
            Ok(assets) => return Some(assets),
            Err(error) => feedback.error(format!("Using the bundled CAD field. {error}")),
        }
    }
    models::Assets::bundled(game, cfg.width_m, cfg.length_m, cfg.game_fixtures)
        .map_err(|error| feedback.error(format!("Could not load the bundled CAD field. {error}")))
        .ok()
}
