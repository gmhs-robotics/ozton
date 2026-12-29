//! Resolve sparse hardware observations in the robot's chassis frame.
//! Simulator snapshots bypass reconstruction and keep their recorded geometry.
mod input;
mod live;
pub use live::LivePose;
mod model;
mod port;
mod prediction;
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
use ozton_analysis::log::{PacketKey, Row, Session};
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
        let at = run.update(&self.model, session, first)?;
        if !at {
            return Ok(None);
        }
        let worker = run.prediction.clone();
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
        let mut frame = self.model.resolve(&inputs, time, prediction.as_deref())?;
        frame.issue = issue;
        Ok(Some(frame))
    }
}

impl Run {
    fn new(model: &Model, session: &Session, first: &Row, clockwise: bool) -> Self {
        Self {
            first: first.packet_key(),
            last: first.packet_key(),
            last_time: first.time,
            count: 0,
            clockwise,
            inputs: Arc::new(Mutex::new(Inputs::new(&model.robot, session))),
            prediction: None,
        }
    }

    fn update(
        &mut self,
        model: &Arc<Model>,
        session: &Session,
        first: &Row,
    ) -> Result<bool, String> {
        let rows = &session.rows;
        let mut offset = self.count;
        if offset != 0
            && !rows
                .get(offset - 1)
                .is_some_and(|r| self.last.matches(r) && r.time == self.last_time)
        {
            // Live windows eventually discard old rows. Retain integrated turns
            // only if the previous boundary still exists on the same clock.
            if let Some(i) = rows
                .iter()
                .rposition(|r| self.last.matches(r) && r.time == self.last_time)
            {
                offset = i + 1;
            } else {
                *self = Self::new(model, session, first, self.clockwise);
                offset = 0;
            }
        }
        let mut input = self.inputs.lock().map_err(|e| e.to_string())?;
        for row in &rows[offset..] {
            if relevant(&row.kind) {
                input.append(&model.robot, row, self.clockwise);
            }
        }
        let last = rows.last().unwrap();
        self.last = last.packet_key();
        self.last_time = last.time;
        self.count = rows.len();
        if self.prediction.is_none()
            && let Some(start) = input.start
            && (model.passive || input.needs_drive)
        {
            self.prediction = Some(Prediction::new(model.clone(), self.inputs.clone(), start)?);
        }
        Ok(input.start.is_some() || input.wheels.at(session.duration).next().is_some())
    }
}
