//! Resolve sparse hardware observations in the robot's chassis frame.
//! Simulator snapshots bypass reconstruction and keep their recorded geometry.
mod input;
mod live;
pub use live::LivePose;
mod model;
mod port;
mod prediction;
mod run;
#[cfg(test)]
mod tests;
mod track;
mod wheels;

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};

use input::Inputs;
pub use input::relevant;
use model::Model;
use ozton_analysis::log::{PacketKey, Session};
use ozton_robot_model::SimRobotSpec;
use ozton_simulator::protocol::BodyPose;
use prediction::Prediction;

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Origin {
    Unknown,
    Predicted,
    Derived,
    Measured,
}

pub struct Frame {
    pub bodies: BTreeMap<String, BodyPose>,
    pub sources: BTreeMap<String, Origin>,
    pub issue: Option<String>,
    pub records: Vec<crate::resolution::Record>,
}

pub struct Reconstruction {
    model: Arc<Model>,
    runs: Mutex<Vec<Run>>,
}

struct Run {
    first: PacketKey,
    last: PacketKey,
    last_time: Option<f64>,
    count: usize,
    rows: usize,
    clockwise: bool,
    inputs: Arc<Mutex<Inputs>>,
    prediction: Option<Prediction>,
}

impl Reconstruction {
    pub fn label<'a>(&'a self, id: &'a str) -> &'a str {
        self.model
            .robot
            .joints
            .iter()
            .find(|j| j.id == id)
            .map_or(id, |j| j.name.as_str())
    }
    pub fn new(robot: &SimRobotSpec) -> Result<Self, String> {
        Ok(Self {
            model: Arc::new(Model::new(robot)?),
            runs: Mutex::default(),
        })
    }

    pub fn pending(&self, session: &Session, time: f64) -> bool {
        let Some(first) = session.rows.first() else {
            return false;
        };
        self.runs.lock().is_ok_and(|runs| {
            runs.iter().any(|run| {
                run.first.matches(first)
                    && run
                        .prediction
                        .as_ref()
                        .is_some_and(|worker| worker.pending(time.min(session.duration)))
            })
        })
    }

    /// Viewports can render measured motion immediately while prediction catches up.
    /// Offline consumers wait for the checkpoint at the requested timestamp.
    pub fn sample(
        &self,
        session: &Session,
        time: f64,
        clockwise: bool,
        wait: bool,
    ) -> Result<Option<Frame>, String> {
        self.sample_inner(session, time, clockwise, Some(wait))
    }

    /// Resolve recorded axes and known CAD relationships. The legacy physics
    /// worker has no calibrated error envelope and cannot supply evidence.
    pub fn kinematics(
        &self,
        session: &Session,
        time: f64,
        clockwise: bool,
    ) -> Result<Option<Frame>, String> {
        self.sample_inner(session, time, clockwise, None)
    }

    fn sample_inner(
        &self,
        session: &Session,
        time: f64,
        clockwise: bool,
        prediction_mode: Option<bool>,
    ) -> Result<Option<Frame>, String> {
        let Some(first) = session.rows.first() else {
            return Ok(None);
        };
        let mut runs = self.runs.lock().map_err(|e| e.to_string())?;
        runs.retain(|r| r.first.retained());
        let run = match runs
            .iter()
            .position(|r| r.first.matches(first) && r.clockwise == clockwise)
        {
            Some(index) => &mut runs[index],
            None => {
                runs.push(Run::new(&self.model, session, first, clockwise));
                runs.last_mut().unwrap()
            }
        };
        let at = run.update(&self.model, session, first, prediction_mode.is_some())?;
        if !at {
            return Ok(None);
        }
        let worker = prediction_mode.and_then(|_| run.prediction.clone());
        let wait = prediction_mode.unwrap_or(false);
        let inputs = run.inputs.clone();
        drop(runs);
        let mut issue = None;
        let prediction = match worker
            .map(|w| w.at(time, session.duration, wait))
            .transpose()
        {
            Ok(p) => p.flatten(),
            Err(e) if wait => return Err(e),
            Err(e) => {
                issue = Some(e);
                None
            }
        };
        let inputs = inputs.lock().map_err(|e| e.to_string())?;
        let mut frame = self.model.resolve(
            &inputs,
            time,
            prediction.as_deref(),
            prediction_mode.is_some(),
        )?;
        if prediction_mode.is_none() && frame.records.is_empty() {
            return Ok(None);
        }
        frame.issue = issue;
        Ok(Some(frame))
    }
}
