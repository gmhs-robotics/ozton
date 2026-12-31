//! Admission and live capture policy shared by session clients.
use std::{
    num::NonZeroUsize,
    path::{Path, PathBuf},
    sync::{Arc, Mutex, Weak},
    time::Instant,
};

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::{
    capture::{InputHandle, InputInfo, SessionOwner},
    WorkspaceError,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Deserialize, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FieldLayout {
    #[serde(rename = "override_match")]
    Match,
    #[serde(rename = "override_skills")]
    Skills,
    #[default]
    Empty,
}
impl FieldLayout {
    pub fn id(self) -> &'static str {
        match self {
            Self::Match => "override_match",
            Self::Skills => "override_skills",
            Self::Empty => "empty",
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Match => "Override Match",
            Self::Skills => "Override Skills",
            Self::Empty => "Empty",
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SimMode {
    Disabled,
    Autonomous,
    Driver,
    Match,
}

#[derive(Debug, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "operation", rename_all = "snake_case", deny_unknown_fields)]
pub enum Action {
    New,
    Overview {
        session: u64,
    },
    Inspect {
        source: u64,
    },
    Close {
        session: u64,
    },
    Remove {
        source: u64,
    },
    Field {
        session: u64,
        layout: FieldLayout,
        estimate_physics: bool,
    },
    Record {
        session: u64,
        enabled: bool,
    },
    AddSimulation {
        layout: FieldLayout,
        mode: SimMode,
        route: Option<String>,
        seed: Option<u64>,
    },
    Simulation {
        source: u64,
        running: bool,
    },
    SimulationControl {
        session: u64,
        mode: SimMode,
    },
    AddPhone {
        session: Option<u64>,
        publisher: String,
    },
    AddUsb {
        session: Option<u64>,
        port: String,
    },
    DiscoverUsb,
    PairPhone,
    Calibrate {
        sessions: Vec<PathBuf>,
    },
    StageCalibration,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum World {
    Shared(&'static str),
    Private,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    pub world: World,
    pub robot: bool,
    pub recordable: bool,
}

impl Capabilities {
    pub fn admit(self, existing: impl IntoIterator<Item = Self>) -> Result<(), &'static str> {
        for other in existing {
            if self.world == World::Private || self.world != other.world {
                return Err("This source needs its own session");
            }
            if self.robot && other.robot {
                return Err("This session already has a robot");
            }
        }
        Ok(())
    }
}

#[derive(Clone, Default)]
pub struct Feed(Arc<Mutex<Publisher>>);

#[derive(Default)]
struct Publisher {
    metadata: Vec<u8>,
    listeners: Vec<(Weak<Mutex<Interval>>, InputHandle)>,
}

struct Interval {
    owner: Option<SessionOwner>,
    failure: Option<String>,
}

impl Feed {
    pub fn new(metadata: Vec<u8>) -> Self {
        Self(Arc::new(Mutex::new(Publisher {
            metadata,
            listeners: Vec::new(),
        })))
    }

    pub fn set_metadata(&self, metadata: Vec<u8>) {
        let mut publisher = self.0.lock().unwrap_or_else(|error| error.into_inner());
        publisher.send(&metadata);
        publisher.metadata = metadata;
    }

    pub fn recording(&self) -> bool {
        self.0
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .listeners
            .iter()
            .any(|(interval, _)| interval.strong_count() > 0)
    }

    pub fn same_stream(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// The producer hands off complete native frames before any display coalescing.
    pub fn publish(&self, frames: &[u8]) -> bool {
        let mut publisher = self.0.lock().unwrap_or_else(|error| error.into_inner());
        publisher.send(frames)
    }
}

impl Publisher {
    fn send(&mut self, frames: &[u8]) -> bool {
        let mut accepted = true;
        self.listeners.retain(|(weak, input)| {
            let Some(interval) = weak.upgrade() else {
                return false;
            };
            let mut state = interval.lock().unwrap_or_else(|error| error.into_inner());
            let Some(owner) = &mut state.owner else {
                return true;
            };
            if let Err(error) = owner.frames(input, frames) {
                state.failure = Some(error.to_string());
                accepted = false;
                return false;
            }
            true
        });
        accepted
    }
}

pub struct Recorder {
    pub path: PathBuf,
    owner: Option<SessionOwner>,
    interval: Option<Arc<Mutex<Interval>>>,
    origin: Instant,
    epoch: u64,
}

impl Recorder {
    pub fn start(project: &Path, inputs: Vec<(InputInfo, Feed)>) -> Result<Self, WorkspaceError> {
        let owner = SessionOwner::new(project)?;
        let mut recorder = Self {
            path: PathBuf::new(),
            owner: Some(owner),
            interval: None,
            origin: Instant::now(),
            epoch: 0,
        };
        recorder.resume(inputs)?;
        Ok(recorder)
    }

    pub fn resume(&mut self, inputs: Vec<(InputInfo, Feed)>) -> Result<(), WorkspaceError> {
        let owner = self.owner.as_mut().ok_or("Already recording")?;
        if inputs.is_empty() {
            return Err("No live inputs".into());
        }
        let mut handles = Vec::new();
        let elapsed = self.origin.elapsed().as_micros().min(i64::MAX as u128) as i64;
        for (info, _) in &inputs {
            let mut info = info.clone();
            info.epoch = self.epoch;
            if let Some(clock) = &mut info.clock {
                clock.first.session_us = clock.first.session_us.saturating_add(elapsed);
            }
            handles.push(owner.attach(info, Arc::default())?);
        }
        if self.epoch == 0 {
            self.path = owner.start(
                &handles,
                NonZeroUsize::new(4096).ok_or("Invalid queue size")?,
            )?;
        } else {
            for handle in &handles {
                owner.include(handle)?;
            }
        }
        let interval = Arc::new(Mutex::new(Interval {
            owner: None,
            failure: None,
        }));
        for ((_, feed), handle) in inputs.iter().zip(handles) {
            let mut publisher = feed.0.lock().unwrap_or_else(|error| error.into_inner());
            if !publisher.metadata.is_empty() {
                owner.frames(&handle, &publisher.metadata)?;
            }
            publisher
                .listeners
                .push((Arc::downgrade(&interval), handle));
        }
        interval
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .owner = self.owner.take();
        self.interval = Some(interval);
        self.epoch += 1;
        Ok(())
    }

    pub fn include(&mut self, mut info: InputInfo, feed: &Feed) -> Result<(), WorkspaceError> {
        let interval = self.interval.as_ref().ok_or("Not recording")?;
        // Publish locks the feed before the interval. Keep that order so the new
        // input, metadata and subscription are atomic with respect to producers.
        let mut publisher = feed.0.lock().unwrap_or_else(|error| error.into_inner());
        let mut state = interval.lock().unwrap_or_else(|error| error.into_inner());
        let owner = state.owner.as_mut().ok_or("Missing session writer")?;
        info.epoch = self.epoch - 1;
        if let Some(clock) = &mut info.clock {
            let elapsed = self.origin.elapsed().as_micros().min(i64::MAX as u128) as i64;
            clock.first.session_us = clock.first.session_us.saturating_add(elapsed);
        }
        let handle = owner.attach(info, Arc::default())?;
        owner.include(&handle)?;
        if !publisher.metadata.is_empty() {
            owner.frames(&handle, &publisher.metadata)?;
        }
        publisher.listeners.push((Arc::downgrade(interval), handle));
        Ok(())
    }

    pub fn failure(&self) -> Option<String> {
        let state = self
            .interval
            .as_ref()?
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        state.failure.clone().or_else(|| {
            state
                .owner
                .as_ref()?
                .worker_failed()
                .then(|| "Recording worker stopped".into())
        })
    }

    fn detach(&mut self) -> Result<(), WorkspaceError> {
        let interval = self.interval.take().ok_or("Not recording")?;
        let mut state = interval.lock().unwrap_or_else(|error| error.into_inner());
        self.owner = state.owner.take();
        if let Some(error) = state.failure.take() {
            return Err(error.into());
        }
        Ok(())
    }

    pub fn pause(&mut self) -> Result<std::sync::mpsc::Receiver<()>, WorkspaceError> {
        self.detach()?;
        self.owner
            .as_ref()
            .ok_or("Missing session writer")?
            .checkpoint()
    }

    pub fn finish(mut self) -> Result<(), WorkspaceError> {
        // Closing the queue drains accepted frames and syncs the file even when
        // a producer failed or there is no room for another checkpoint.
        let detached = if self.interval.is_some() {
            self.detach()
        } else {
            Ok(())
        };
        self.owner
            .as_mut()
            .ok_or("Missing session writer")?
            .stop()?;
        detached
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn admission_depends_only_on_claims() {
        let observer = Capabilities {
            world: World::Shared("test"),
            robot: false,
            recordable: true,
        };
        let robot = Capabilities {
            robot: true,
            ..observer
        };
        let private = Capabilities {
            world: World::Private,
            ..observer
        };
        assert!(observer.admit([robot, observer]).is_ok());
        assert!(robot.admit([observer, observer]).is_ok());
        assert!(robot.admit([observer, robot]).is_err());
        for source in [observer, robot, private] {
            assert!(private.admit([source]).is_err());
            assert!(source.admit([private]).is_err());
        }
    }
}
