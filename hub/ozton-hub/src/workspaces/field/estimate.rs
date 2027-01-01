use std::{
    cell::RefCell,
    collections::BTreeMap,
    rc::Rc,
    sync::{mpsc, Arc},
};

use ozton_scene::resolution::{Origin, Query};
use ozton_simulator::{competition, physics::ObservedField, protocol::BodyPose};

use super::{Data, Tab, Workspace};
use crate::scene::DynamicPiece;

pub(crate) type Shared = Rc<RefCell<Estimate>>;
#[derive(Default)]
pub(crate) struct Estimate {
    pub enabled: bool,
    worker: Option<Worker>,
    pub frame: Option<Arc<Frame>>,
    pub revision: u64,
    pub issue: Option<String>,
}
pub(crate) struct Frame {
    pub pieces: Vec<DynamicPiece>,
    pub fixtures: Option<ozton_simulator::ScoreRecord>,
}
#[derive(Clone, Debug, PartialEq)]
enum SourceClock {
    Camera {
        publisher: String,
        lock: String,
    },
    Timeline {
        channel: &'static str,
        stream: Option<u64>,
    },
}

#[derive(Clone, Debug, PartialEq)]
struct Stamp {
    clock: SourceClock,
    seconds: f64,
    articulated: bool,
}

impl Stamp {
    fn interval(&self, previous: &Self) -> Option<f64> {
        let delta = self.seconds - previous.seconds;
        (self.clock == previous.clock
            && self.articulated == previous.articulated
            && delta > 0.
            && delta <= ObservedField::MAX_INTERVAL_S)
            .then_some(delta)
    }
}

struct Observation {
    stamp: Stamp,
    pose: [f64; 3],
    bodies: Option<BTreeMap<String, BodyPose>>,
    mode: competition::Snapshot,
}
struct Worker {
    key: String,
    input: mpsc::SyncSender<Observation>,
    output: mpsc::Receiver<Result<Frame, String>>,
    last: Option<Stamp>,
}
impl Estimate {
    pub fn reset(&mut self, enabled: bool) {
        *self = Self {
            enabled,
            revision: self.revision.wrapping_add(1),
            ..Default::default()
        };
    }

    fn drain(&mut self) -> Result<(), String> {
        if let Some(worker) = &self.worker {
            for frame in worker.output.try_iter() {
                self.frame = Some(Arc::new(frame?));
                self.revision = self.revision.wrapping_add(1);
            }
        }
        Ok(())
    }

    fn update(&mut self, tab: &Tab, observation: Observation) -> Result<(), String> {
        let key = tab.geometry.revision().0;
        let stamp = &observation.stamp;
        if let Some(worker) = &self.worker {
            let rewind = worker.last.as_ref().is_some_and(|last| {
                matches!(tab.source, super::Source::Replay { .. }) && stamp.seconds < last.seconds
            });
            if worker.key != key || rewind {
                self.reset(true);
            } else if worker
                .last
                .as_ref()
                .is_some_and(|last| stamp.clock == last.clock && stamp.seconds <= last.seconds)
            {
                return Ok(());
            }
        }
        if self.worker.is_none() {
            let model = tab.geometry.robot().ok_or("Waiting for robot CAD")?;
            let robot = model.reconstruction.robot_spec().clone();
            let layout = tab.replay.field_layout().id();
            let (input, events) = mpsc::sync_channel::<Observation>(2);
            let (output, frames) = mpsc::sync_channel(2);
            std::thread::Builder::new()
                .name("field-physics".into())
                .spawn(move || {
                    let mut world = None;
                    let mut last = None;
                    for event in events {
                        let result = (|| -> Result<_, ozton_simulator::SimulationError> {
                            if world.is_none() {
                                world =
                                    Some(ObservedField::new(robot.clone(), layout, event.pose)?);
                            }
                            let field = world.as_mut().ok_or("Missing field")?;
                            if let Some(seconds) = last
                                .as_ref()
                                .and_then(|previous| event.stamp.interval(previous))
                            {
                                field.advance(
                                    seconds,
                                    event.pose,
                                    event.bodies.as_ref(),
                                    event.mode,
                                )?;
                            } else {
                                field.reanchor(event.pose, event.bodies.as_ref())?;
                            }
                            last = Some(event.stamp);
                            Ok(Frame {
                                pieces: ozton_scene::simulation::pieces_from_wire(
                                    &field.world().wire_pieces(),
                                ),
                                fixtures: field.world().evaluate_score(),
                            })
                        })()
                        .map_err(|error| error.to_string());
                        let failed = result.is_err();
                        if output.send(result).is_err() || failed {
                            break;
                        }
                    }
                })
                .map_err(|error| error.to_string())?;
            self.worker = Some(Worker {
                key: key.into(),
                input,
                output: frames,
                last: None,
            });
        }
        if let Some(worker) = &mut self.worker {
            let stamp = stamp.clone();
            match worker.input.try_send(observation) {
                Ok(()) => worker.last = Some(stamp),
                Err(mpsc::TrySendError::Full(_)) => {}
                Err(mpsc::TrySendError::Disconnected(_)) => {
                    return Err("Field physics stopped".into())
                }
            }
        }
        Ok(())
    }
}

impl Workspace {
    pub(super) fn update_estimates(&self) {
        for (id, tab) in self.session_views() {
            let mut estimate = tab.replay.estimate.borrow_mut();
            if !estimate.enabled {
                continue;
            }
            if self.supplies_field_objects(id) {
                if estimate.worker.is_some() || estimate.frame.is_some() {
                    estimate.reset(true);
                }
                estimate.issue = Some("Using source field objects".into());
                continue;
            }
            // A missing detection is not a fresh field. Keep the last estimate
            // visible and collect pending frames even when tracking is interrupted.
            let result = estimate.drain().and_then(|()| {
                let observation = self.observation(id, tab)?;
                estimate.update(tab, observation)
            });
            estimate.issue = result.err();
        }
    }
    fn observation(&self, id: u64, tab: &Tab) -> Result<Observation, String> {
        let mut mode = competition::DRIVER;
        let mut bodies = None;
        if let Some(Data::Telemetry(data)) = &tab.data {
            let seconds = tab.replay.t;
            let session = data.scene_session(tab.replay.follow_live);
            if let Some(session) = session {
                if let Some(row) = session.latest(session.competition_stream(), seconds) {
                    mode = match row.text("mode") {
                        "disabled" => competition::DISABLED,
                        "autonomous" => competition::AUTONOMOUS,
                        _ => competition::DRIVER,
                    };
                }
                let scene = Query {
                    session: Some(session),
                    seconds,
                    model: tab.geometry.robot().map(|m| &m.reconstruction),
                    ..Default::default()
                }
                .resolve();
                bodies = scene
                    .motion
                    .ok()
                    .filter(|m| m.evidence.origin == Origin::Kinematics)
                    .map(|m| m.value.bodies.into_owned());
                if let Ok(sample) = scene.primary {
                    let pose = sample.value;
                    let heading = if tab.geometry.cfg.clockwise_heading {
                        -pose.h
                    } else {
                        pose.h
                    };
                    return Ok(Observation {
                        stamp: Stamp {
                            clock: SourceClock::Timeline {
                                channel: sample.evidence.channel,
                                stream: sample.evidence.records.first().map(|r| r.stream),
                            },
                            seconds: if sample.evidence.origin == Origin::Recorded {
                                seconds - sample.evidence.age_s
                            } else {
                                seconds
                            },
                            articulated: bodies.is_some(),
                        },
                        pose: [pose.x, pose.y, heading].map(f64::from),
                        bodies,
                        mode: competition::Snapshot::from_flags(mode),
                    });
                }
            }
        }
        let cameras: Vec<_> = self
            .tabs
            .iter()
            .filter(|view| self.session_id(view.id) == Some(id))
            .filter_map(|view| match &view.source {
                super::Source::Camera(view) => Some(view.publisher.clone()),
                _ => None,
            })
            .collect();
        let reference = crate::companion::fusion::fuse_cameras(&self.publishers, &cameras)
            .ok_or("Waiting for a measured robot pose")?;
        let (publisher, sample) = reference
            .contributors
            .iter()
            .filter_map(|name| Some((name, self.publishers.get(name)?.current_reference()?)))
            .max_by_key(|(_, sample)| sample.capture_unix_us)
            .ok_or("Waiting for camera")?;
        // Socket delivery can batch several exposures into a single poll.
        // Receipt time would give the kinematic robot an arbitrary velocity.
        Ok(Observation {
            stamp: Stamp {
                clock: SourceClock::Camera {
                    publisher: publisher.clone(),
                    lock: sample.lock_id.clone(),
                },
                seconds: sample.capture_unix_us as f64 / 1_000_000.,
                articulated: bodies.is_some(),
            },
            pose: [reference.x_m, reference.y_m, reference.heading_rad].map(f64::from),
            bodies,
            mode: competition::Snapshot::from_flags(mode),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_continuous_observations_drive_contacts() {
        let first = Stamp {
            clock: SourceClock::Camera {
                publisher: "phone".into(),
                lock: "tripod".into(),
            },
            seconds: 1_798_707_911.224,
            articulated: false,
        };
        let mut next = first.clone();
        assert_eq!(next.interval(&first), None);
        next.seconds += 0.125;
        assert_eq!(next.interval(&first), Some(0.125));
        next.seconds += 0.5;
        assert_eq!(next.interval(&first), None);
        assert_eq!(first.interval(&next), None);
        next.seconds = first.seconds + 0.125;
        next.articulated = true;
        assert_eq!(next.interval(&first), None);
        next.articulated = false;
        next.clock = SourceClock::Timeline {
            channel: "robot",
            stream: Some(1),
        };
        assert_eq!(next.interval(&first), None);
    }
}
