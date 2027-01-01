//! Shared CAD assets and per-session field geometry.

use std::{
    cell::{OnceCell, RefCell},
    collections::{BTreeMap, HashMap, VecDeque},
    path::{Path, PathBuf},
    rc::{Rc, Weak},
    sync::{Arc, Weak as SyncWeak},
    thread::{self, JoinHandle},
};

use ozton_analysis::project::{CadJoint, Config, Project, RobotTag};
use ozton_simulator::{games::ProjectGame, SimRobotSpec};

use crate::{
    app::feedback::Feedback,
    log,
    models::{self, RobotModel},
};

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
    pub fn robot(&self) -> Option<&RobotModel> {
        self.robot.as_deref()?.model()
    }

    pub fn shared_robot(&self) -> Option<Arc<RobotModel>> {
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
    fields: HashMap<String, SyncWeak<models::Assets>>,
    robots: RobotCache,
}

impl Cache {
    pub fn prune(&mut self) {
        self.fields.retain(|_, asset| asset.strong_count() > 0);
    }

    pub fn poll(&mut self, feedback: &mut Feedback) {
        self.robots.poll(feedback);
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
        camera: bool,
        recording: Option<(usize, &log::Session)>,
        feedback: &mut Feedback,
    ) {
        let tags = project.map(Project::all_robot_tags).unwrap_or_default();
        let scene = project.map(|p| &p.scene);
        let simulation_joints = project
            .filter(|p| spec.is_some() && !p.simulation_replay_joints.is_empty())
            .map(|p| &p.simulation_replay_joints);
        let key = format!(
            "{root:?}|{camera}|{tags:?}|{:?}|{scene:?}|{simulation_joints:?}|{spec_revision}|{}|{:?}",
            project.map(|p| p.game.id()),
            spec.is_some(),
            recording.map(|(index, session)| (index, std::ptr::from_ref(session))),
        );
        if geometry.key == key {
            return;
        }
        geometry.key = key;
        let mut cfg = scene.filter(|_| !camera).cloned().unwrap_or_default();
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
        if camera {
            let span = 2.0 * crate::field_map::field_map().gps.inner_wall_m;
            cfg.width_m = span;
            cfg.length_m = span;
        }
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
            "{root:?}|{spec_revision}|{sim_path:?}|{tags:?}|{simulation_joints:?}|{}|{}",
            cfg.robot_center_right_m, cfg.robot_center_forward_m,
        );
        geometry.robot = self.robots.get(robot_key, || match (spec, sim_path) {
            (Some(spec), Some(path)) => Some(RobotLoad {
                tags,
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
    items: &mut HashMap<String, SyncWeak<T>>,
    key: String,
    load: impl FnOnce() -> Option<T>,
) -> Option<Arc<T>> {
    if let Some(value) = items.get(&key).and_then(SyncWeak::upgrade) {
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

struct RobotLoad {
    tags: Vec<RobotTag>,
    spec: Box<SimRobotSpec>,
    previous: Option<Arc<RobotModel>>,
    path: PathBuf,
    joints: Option<BTreeMap<String, CadJoint>>,
}

impl RobotLoad {
    fn run(self) -> Result<RobotModel, crate::HubError> {
        let mut model = RobotModel::load_reusing(
            &self.spec,
            &self.path,
            self.joints.as_ref(),
            self.previous.as_deref(),
        )?;
        model.mount_tags(&self.tags);
        Ok(model)
    }
}

struct RobotAsset {
    pending: RefCell<Option<RobotLoad>>,
    // Keep the source available across superseded drag updates, including
    // the interval when the worker owns the pending request.
    previous: RefCell<Option<Arc<RobotModel>>>,
    result: OnceCell<Option<Arc<RobotModel>>>,
}

impl RobotAsset {
    fn model(&self) -> Option<&RobotModel> {
        self.result.get()?.as_deref()
    }

    fn shared(&self) -> Option<Arc<RobotModel>> {
        self.result.get()?.clone()
    }

    fn reuse_source(&self) -> Option<Arc<RobotModel>> {
        self.result
            .get()
            .cloned()
            .unwrap_or_else(|| self.previous.borrow().clone())
    }

    fn loading(&self) -> bool {
        self.result.get().is_none()
    }

    fn complete(&self, result: Result<RobotModel, crate::HubError>, feedback: &mut Feedback) {
        let model = result
            .map_err(|error| feedback.error(format!("Could not load robot CAD bundle: {error}")))
            .ok();
        let _ = self.result.set(model.map(Arc::new));
        self.previous.take();
    }
}

struct ActiveLoad {
    asset: Weak<RobotAsset>,
    worker: JoinHandle<Result<RobotModel, crate::HubError>>,
}

#[derive(Default)]
struct RobotCache {
    assets: HashMap<String, Weak<RobotAsset>>,
    queue: VecDeque<Weak<RobotAsset>>,
    active: Option<ActiveLoad>,
}

impl RobotCache {
    fn get(
        &mut self,
        key: String,
        request: impl FnOnce() -> Option<RobotLoad>,
    ) -> Option<Rc<RobotAsset>> {
        if let Some(asset) = self.assets.get(&key).and_then(Weak::upgrade) {
            return Some(asset);
        }
        let request = request()?;
        let asset = Rc::new(RobotAsset {
            previous: RefCell::new(request.previous.clone()),
            pending: RefCell::new(Some(request)),
            result: OnceCell::new(),
        });
        let handle = Rc::downgrade(&asset);
        self.assets.insert(key, handle.clone());
        self.queue.push_back(handle);
        Some(asset)
    }

    fn poll(&mut self, feedback: &mut Feedback) {
        self.assets.retain(|_, asset| asset.strong_count() > 0);
        self.queue.retain(|asset| asset.strong_count() > 0);
        if let Some(active) = &self.active {
            if !active.worker.is_finished() {
                return;
            }
            if let Some(ActiveLoad { asset, worker }) = self.active.take() {
                let result = worker
                    .join()
                    .unwrap_or_else(|_| Err("CAD loader stopped".into()));
                if let Some(asset) = asset.upgrade() {
                    asset.complete(result, feedback);
                }
            }
        }
        let Some(asset) = self.queue.pop_front().and_then(|asset| asset.upgrade()) else {
            return;
        };
        let Some(request) = asset.pending.take() else {
            return;
        };
        match thread::Builder::new()
            .name("ozton-cad-loader".into())
            .spawn(move || request.run())
        {
            Ok(worker) => {
                self.active = Some(ActiveLoad {
                    asset: Rc::downgrade(&asset),
                    worker,
                })
            }
            Err(error) => asset.complete(Err(error.into()), feedback),
        }
    }
}
