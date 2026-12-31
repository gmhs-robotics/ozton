use std::{
    cell::RefCell,
    collections::BTreeMap,
    rc::Rc,
    sync::{mpsc, Arc},
    time::Instant,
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
struct Observation {
    time: f64,
    pose: [f64; 3],
    bodies: Option<BTreeMap<String, BodyPose>>,
    mode: competition::Snapshot,
}
struct Worker {
    key: String,
    input: mpsc::SyncSender<Observation>,
    output: mpsc::Receiver<Result<Frame, String>>,
    last: f64,
}
impl Estimate {
    pub fn reset(&mut self, enabled: bool) {
        *self = Self {
            enabled,
            revision: self.revision.wrapping_add(1),
            ..Default::default()
        };
    }

    fn update(&mut self, tab: &Tab, observation: Observation) -> Result<(), String> {
        let key = tab.geometry.revision().0;
        let time = observation.time;
        if self
            .worker
            .as_ref()
            .is_some_and(|w| w.key != key || !(0.0..=0.25).contains(&(time - w.last)))
        {
            self.reset(true);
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
                    let mut last = time;
                    for event in events {
                        let result = (|| -> Result<_, ozton_simulator::SimulationError> {
                            if world.is_none() {
                                world =
                                    Some(ObservedField::new(robot.clone(), layout, event.pose)?);
                            }
                            let field = world.as_mut().ok_or("Missing field")?;
                            if event.time > last {
                                field.advance(
                                    event.time - last,
                                    event.pose,
                                    event.bodies.as_ref(),
                                    event.mode,
                                )?;
                            }
                            last = event.time;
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
                last: f64::NEG_INFINITY,
            });
        }
        if let Some(worker) = &mut self.worker {
            for frame in worker.output.try_iter() {
                self.frame = Some(Arc::new(frame?));
                self.revision = self.revision.wrapping_add(1);
            }
            if time > worker.last {
                match worker.input.try_send(observation) {
                    Ok(()) => worker.last = time,
                    Err(mpsc::TrySendError::Full(_)) => {}
                    Err(mpsc::TrySendError::Disconnected(_)) => {
                        return Err("Field physics stopped".into())
                    }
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
            let observation = self.observation(id, tab);
            let result = observation.and_then(|sample| estimate.update(tab, sample));
            if result.is_err() && (estimate.frame.is_some() || estimate.worker.is_some()) {
                estimate.reset(true);
            }
            estimate.issue = result.err();
        }
    }
    fn observation(&self, id: u64, tab: &Tab) -> Result<Observation, String> {
        if self.supplies_field_objects(id) {
            return Err("Using source field objects".into());
        }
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
                        time: seconds,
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
        let sample = cameras
            .iter()
            .filter_map(|name| Some(self.publishers.get(name)?.pose.as_ref()?.received))
            .max()
            .ok_or("Waiting for camera")?;
        static ORIGIN: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
        let time = sample
            .saturating_duration_since(*ORIGIN.get_or_init(|| sample))
            .as_secs_f64();
        Ok(Observation {
            time,
            pose: [reference.x_m, reference.y_m, reference.heading_rad].map(f64::from),
            bodies,
            mode: competition::Snapshot::from_flags(mode),
        })
    }
}
