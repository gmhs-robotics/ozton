//! Shares Onshape CAD bundle GLB loads across views and keeps decoding off the UI thread.
use std::{
    cell::{OnceCell, RefCell},
    collections::{BTreeMap, HashMap, VecDeque},
    path::PathBuf,
    rc::{Rc, Weak},
    sync::Arc,
    thread::{self, JoinHandle},
};

use ozton_analysis::project::CadJoint;
use ozton_simulator::SimRobotSpec;

use crate::{app::feedback::Feedback, models::RobotModel};

pub(super) struct RobotLoad {
    pub tags: Vec<ozton_analysis::project::RobotTag>,
    pub spec: Box<SimRobotSpec>,
    pub previous: Option<Arc<RobotModel>>,
    pub path: PathBuf,
    pub joints: Option<BTreeMap<String, CadJoint>>,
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

pub(super) struct RobotAsset {
    pending: RefCell<Option<RobotLoad>>,
    // Keep the source available across superseded drag updates, including
    // the interval when the worker owns the pending request.
    previous: RefCell<Option<Arc<RobotModel>>>,
    result: OnceCell<Option<Arc<RobotModel>>>,
}

impl RobotAsset {
    pub(super) fn model(&self) -> Option<&RobotModel> {
        self.result.get()?.as_deref()
    }

    pub(super) fn shared(&self) -> Option<Arc<RobotModel>> {
        self.result.get()?.clone()
    }

    pub(super) fn reuse_source(&self) -> Option<Arc<RobotModel>> {
        self.result
            .get()
            .cloned()
            .unwrap_or_else(|| self.previous.borrow().clone())
    }

    pub(super) fn loading(&self) -> bool {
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
            Err(error) => asset.complete(Err(error.into()), feedback),
        }
    }
}
