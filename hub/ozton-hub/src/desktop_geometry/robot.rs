//! Shares robot GLB loads across views and keeps decoding off the UI thread.
use std::{
    cell::{OnceCell, RefCell},
    collections::{BTreeMap, HashMap, VecDeque},
    path::PathBuf,
    rc::{Rc, Weak},
    thread::{self, JoinHandle},
};

use ozton_analysis::project::{Cad, CadJoint, Config};
use ozton_sim_core::SimRobotSpec;

use crate::{desktop_feedback::Feedback, models::RobotModel};

pub(super) enum RobotLoad {
    Project {
        cad: Cad,
        cfg: Box<Config>,
        root: PathBuf,
    },
    Simulation {
        spec: Box<SimRobotSpec>,
        path: PathBuf,
        joints: Option<BTreeMap<String, CadJoint>>,
    },
}

impl RobotLoad {
    fn run(self) -> Result<RobotModel, String> {
        match self {
            Self::Project { cad, cfg, root } => RobotModel::load(&cad, &cfg, &root),
            Self::Simulation { spec, path, joints } => {
                RobotModel::load_sim(&spec, &path, joints.as_ref())
            }
        }
    }
}

pub(super) struct RobotAsset {
    pending: RefCell<Option<RobotLoad>>,
    result: OnceCell<Option<RobotModel>>,
}

impl RobotAsset {
    pub(super) fn model(&self) -> Option<&RobotModel> {
        self.result.get()?.as_ref()
    }

    pub(super) fn loading(&self) -> bool {
        self.result.get().is_none()
    }

    fn complete(&self, result: Result<RobotModel, String>, feedback: &mut Feedback) {
        let model = result
            .map_err(|error| feedback.error(format!("Could not load robot GLB: {error}")))
            .ok();
        let _ = self.result.set(model);
    }
}

struct ActiveLoad {
    asset: Weak<RobotAsset>,
    worker: JoinHandle<Result<RobotModel, String>>,
}

#[derive(Default)]
pub(super) struct RobotCache {
    assets: HashMap<String, Weak<RobotAsset>>,
    queue: VecDeque<Weak<RobotAsset>>,
    active: Option<ActiveLoad>,
}

impl RobotCache {
    pub(super) fn get(
        &mut self,
        key: String,
        request: impl FnOnce() -> Option<RobotLoad>,
    ) -> Option<Rc<RobotAsset>> {
        if let Some(asset) = self.assets.get(&key).and_then(Weak::upgrade) {
            return Some(asset);
        }
        let asset = Rc::new(RobotAsset {
            pending: RefCell::new(Some(request()?)),
            result: OnceCell::new(),
        });
        let handle = Rc::downgrade(&asset);
        self.assets.insert(key, handle.clone());
        self.queue.push_back(handle);
        Some(asset)
    }

    pub(super) fn poll(&mut self, feedback: &mut Feedback) {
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
            Err(error) => asset.complete(Err(error.to_string()), feedback),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shares_background_load_and_drops_unused_requests() {
        let directory = tempfile::tempdir().unwrap();
        let path = PathBuf::from("robot.glb");
        std::fs::write(
            directory.path().join(&path),
            include_bytes!("../../models/cup.glb"),
        )
        .unwrap();
        let request = |path| RobotLoad::Project {
            cad: Cad {
                path,
                metres_per_unit: 1.0,
                translation_right_forward_up_m: [0.0; 3],
                rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
                joints: BTreeMap::new(),
            },
            cfg: Box::default(),
            root: directory.path().to_path_buf(),
        };
        let mut cache = RobotCache::default();
        let unused = cache.get("old".into(), || Some(request("old.glb".into())));
        drop(unused);
        let asset = cache.get("robot".into(), || Some(request(path))).unwrap();
        let other = cache
            .get("robot".into(), || panic!("reused GLB load"))
            .unwrap();
        assert!(Rc::ptr_eq(&asset, &other));
        assert!(asset.loading());
        assert!(asset.model().is_none());

        let mut feedback = Feedback::default();
        cache.poll(&mut feedback);
        assert!(cache.queue.is_empty());
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while asset.loading() && std::time::Instant::now() < deadline {
            thread::sleep(std::time::Duration::from_millis(1));
            cache.poll(&mut feedback);
        }
        assert!(asset.model().is_some());
        assert!(!asset.loading());
    }
}
