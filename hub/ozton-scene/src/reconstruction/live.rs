//! Camera-only sources have no recording cursor. Keep just the latest
//! rolling coordinates per view, and reset their reference on a new lock.
use std::{sync::Weak, time::Instant};

use super::{Frame, Model, Reconstruction, wheels::Wheels};
use crate::poses::Pose;

#[derive(Default)]
pub struct LivePose {
    model: Weak<Model>,
    wheels: Option<Wheels>,
    lock: Option<(String, u16)>,
    clock: Option<Instant>,
}

impl Reconstruction {
    pub fn observe_pose(
        &self,
        state: &mut LivePose,
        pose: Pose,
        lock: Option<(&str, u16)>,
    ) -> Result<Frame, String> {
        let model = std::sync::Arc::downgrade(&self.model);
        if !model.ptr_eq(&state.model) {
            state.model = model;
            state.wheels = None;
        }
        let wheels = state
            .wheels
            .get_or_insert_with(|| Wheels::new(&self.model.robot));
        if lock != state.lock.as_ref().map(|(name, tag)| (name.as_str(), *tag)) {
            wheels.reset();
            state.lock = lock.map(|(name, tag)| (name.to_owned(), tag));
        }
        let time = state
            .clock
            .get_or_insert_with(Instant::now)
            .elapsed()
            .as_secs_f64();
        wheels.advance(pose, time);
        self.model.resolve(self.model.rolling(wheels))
    }
}
