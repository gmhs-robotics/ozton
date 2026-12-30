//! The physics worker advances only forwards. Checkpoints contain solver
//! output in generalized coordinates, independent of the display frame rate.
use std::{
    collections::VecDeque,
    sync::{Arc, Condvar, Mutex, mpsc},
    thread,
};

use ozton_robot_model::components::ComponentProfiles;
mod solver;

use super::{input::Inputs, model::Model};

const PERIOD: f64 = ozton_log::shaft::PERIOD.as_secs_f64();

#[derive(Default)]
struct History {
    poses: VecDeque<(usize, Arc<ComponentProfiles>)>,
    requested: Option<usize>,
    error: Option<String>,
}

impl History {
    fn pose(&self, target: usize) -> Option<&Arc<ComponentProfiles>> {
        self.poses
            .iter()
            .find(|(i, _)| *i == target)
            .map(|(_, pose)| pose)
    }

    fn push(&mut self, index: usize, pose: ComponentProfiles) {
        // Only retain the window in which inputs may be interpolated.
        let capacity = (ozton_analysis::mechanism_playback::MAX_GAP_S / PERIOD).ceil() as usize + 1;
        if self.poses.len() == capacity {
            self.poses.pop_front();
        }
        self.poses.push_back((index, Arc::new(pose)));
        if self.requested == Some(index) {
            self.requested = None;
        }
    }
}

#[derive(Default)]
struct Output {
    // Serialize blocking seeks so their target cannot be evicted before delivery.
    seek: Mutex<()>,
    history: Mutex<History>,
    changed: Condvar,
}

#[derive(Clone)]
pub(super) struct Prediction {
    start: f64,
    request: mpsc::Sender<usize>,
    output: Arc<Output>,
}

impl Prediction {
    pub fn new(model: Arc<Model>, inputs: Arc<Mutex<Inputs>>, start: f64) -> Result<Self, String> {
        let (request, requests) = mpsc::channel();
        let output = Arc::new(Output::default());
        let sink = Arc::downgrade(&output);
        thread::Builder::new()
            .name("ozton-motion".into())
            .spawn(move || {
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    solver::solve(&model, &inputs, start, requests, &sink)
                }))
                .unwrap_or_else(|_| {
                    Err("Physics reconstruction worker stopped unexpectedly".into())
                });
                if let Err(e) = result
                    && let Some(out) = sink.upgrade()
                    && let Ok(mut history) = out.history.lock()
                {
                    history.error = Some(e);
                    out.changed.notify_all();
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            start,
            request,
            output,
        })
    }

    fn index(&self, time: f64) -> usize {
        ((time - self.start) / PERIOD).floor() as usize
    }

    pub fn pending(&self, time: f64) -> bool {
        time >= self.start
            && self
                .output
                .history
                .lock()
                .is_ok_and(|h| h.error.is_none() && h.pose(self.index(time)).is_none())
    }

    pub fn at(
        &self,
        time: f64,
        until: f64,
        wait: bool,
    ) -> Result<Option<Arc<ComponentProfiles>>, String> {
        if time < self.start {
            return Ok(None);
        }
        let target = self.index(time.min(until));
        let output = &self.output;
        let _seek = if wait {
            output.seek.lock().map_err(|e| e.to_string())?
        } else {
            match output.seek.try_lock() {
                Ok(guard) => guard,
                Err(std::sync::TryLockError::WouldBlock) => return Ok(None),
                Err(e) => return Err(e.to_string()),
            }
        };
        let mut history = output.history.lock().map_err(|e| e.to_string())?;
        loop {
            if let Some(pose) = history.pose(target) {
                return Ok(Some(pose.clone()));
            }
            if let Some(error) = &history.error {
                return Err(error.clone());
            }
            if history.requested.is_none() {
                self.request.send(target).map_err(|e| e.to_string())?;
                history.requested = Some(target);
            }
            if !wait {
                return Ok(None);
            }
            history = output.changed.wait(history).map_err(|e| e.to_string())?;
        }
    }
}
