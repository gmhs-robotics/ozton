//! Resolve sparse hardware observations in the robot's chassis frame.
//! Simulator snapshots bypass reconstruction and keep their recorded geometry.
mod input;
mod live;
pub use live::LivePose;
mod model;
mod port;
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
    inputs: Inputs,
}

impl Reconstruction {
    pub fn robot_spec(&self) -> &SimRobotSpec {
        &self.model.robot
    }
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

    pub(crate) fn kinematics(
        &self,
        frame: crate::replay::Frame<'_>,
    ) -> Result<Option<Frame>, String> {
        let session = frame.session();
        let Some(first) = session.rows.first() else {
            return Ok(None);
        };
        let mut runs = self.runs.lock().map_err(|error| error.to_string())?;
        runs.retain(|run| run.first.retained());
        let run = match runs.iter_mut().find(|run| run.first.matches(first)) {
            Some(run) => run,
            None => {
                runs.push(Run::new(&self.model, first));
                runs.last_mut().ok_or("Missing reconstruction run")?
            }
        };
        run.update(&self.model, session, first);
        let observations = self.model.observations(&run.inputs, frame);
        drop(runs);
        if observations.axes.iter().all(Option::is_none) && observations.slides.is_empty() {
            return Ok(None);
        }
        self.model.resolve(observations).map(Some)
    }
}
