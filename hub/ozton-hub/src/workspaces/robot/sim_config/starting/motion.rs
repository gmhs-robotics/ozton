//! The solver runs independently of rendering. Keep only the newest frame,
//! even when the viewport takes longer than a physics batch to draw.
use std::{
    collections::BTreeMap,
    f64::consts::TAU,
    sync::{mpsc, Arc, Mutex},
    time::{Duration, Instant},
};

use ozton_robot_model::{
    components::{mechanical::cable::CableState, ComponentProfiles},
    SimRobotSpec,
};
use ozton_simulator::{physics::JointPreview, protocol::BodyPose};

pub(crate) struct Frame {
    pub bodies: BTreeMap<String, BodyPose>,
    pub time: f64,
    pub angle: f64,
    pub cables: BTreeMap<String, CableState>,
    pub pose: Result<ComponentProfiles, String>,
    reached: bool,
    command: Command,
}

#[derive(Clone, Copy, PartialEq)]
struct Command {
    target: f64,
    speed: f64,
    paused: bool,
}

type Mailbox = Arc<Mutex<Option<Result<Frame, String>>>>;
pub(super) struct Motion {
    pub revision: u64,
    pub target: f64,
    pub frame: Option<Frame>,
    pub paused: bool,
    sent: Option<Command>,
    commands: mpsc::Sender<Command>,
    frames: Mailbox,
    worker: std::thread::JoinHandle<()>,
}

impl Motion {
    pub fn new(spec: SimRobotSpec, joint: String, revision: u64, target: f64) -> Self {
        let (commands, rx) = mpsc::channel();
        let frames = Mailbox::default();
        let output = frames.clone();
        let worker = std::thread::spawn(move || {
            if let Err(e) = simulate(spec, &joint, rx, &output) {
                *output.lock().unwrap() = Some(Err(e.to_string()));
            }
        });
        Self {
            revision,
            commands,
            frames,
            worker,
            frame: None,
            paused: false,
            sent: None,
            target,
        }
    }

    pub fn resume(&mut self) {
        if self.paused {
            self.sent = None;
            self.paused = false;
        }
    }

    pub fn at_target(&self) -> bool {
        self.frame
            .as_ref()
            .is_some_and(|f| f.reached && f.command.target == self.target)
    }
    pub fn moving(&self) -> bool {
        !self.paused
            || self.frame.as_ref().is_none_or(|f| {
                Some(f.command) != self.sent || !(f.command.paused || f.reached || f.pose.is_err())
            })
    }

    pub fn poll(&mut self, speed: f64) -> Result<(), String> {
        let result = self.frames.lock().unwrap().take();
        if let Some(result) = result {
            let frame = result?;
            if Some(frame.command) == self.sent
                && frame.command.target == self.target
                && (frame.pose.is_err() || frame.reached)
            {
                self.paused = true;
            }
            self.frame = Some(frame);
        }
        let command = Command {
            target: self.target,
            speed: speed * TAU,
            paused: self.paused,
        };
        if self.worker.is_finished() {
            return Err("Joint preview stopped.".into());
        }
        if Some(command) != self.sent && self.moving() {
            self.commands
                .send(command)
                .map_err(|_| "Joint preview stopped.")?;
            self.sent = Some(command);
        }
        Ok(())
    }
}

fn simulate(
    spec: SimRobotSpec,
    joint: &str,
    rx: mpsc::Receiver<Command>,
    output: &Mailbox,
) -> Result<(), ozton_simulator::SimulationError> {
    let mut preview = JointPreview::new(spec, joint)?;
    // Commands interrupt the wait between frames. The contact solver still
    // advances in whole production steps, never in variable render deltas.
    let mut next = rx.recv().ok();
    while let Some(mut command) = next {
        for latest in rx.try_iter() {
            command = latest;
        }
        let start = Instant::now();
        let before = preview.world().sim_time_s;
        let mut reached = false;
        while !command.paused && preview.world().sim_time_s - before < 1. / 60. {
            reached = preview.advance(command.target, command.speed)?;
            if reached {
                break;
            }
        }
        let world = preview.world();
        let pose = preview.capture().map_err(|e| e.to_string());
        let stop = command.paused || reached || pose.is_err();
        *output.lock().unwrap() = Some(Ok(Frame {
            time: world.sim_time_s,
            angle: preview.angle(),
            command,
            reached,
            pose,
            cables: world.cable_states(),
            bodies: world
                .body_poses()
                .into_iter()
                .map(|(id, b)| (id.to_owned(), b))
                .collect(),
        }));
        next = if stop {
            rx.recv().ok()
        } else {
            let delay =
                Duration::from_secs_f64(world.sim_time_s - before).saturating_sub(start.elapsed());
            match rx.recv_timeout(delay) {
                Ok(cmd) => Some(cmd),
                Err(mpsc::RecvTimeoutError::Timeout) => Some(command),
                Err(mpsc::RecvTimeoutError::Disconnected) => None,
            }
        };
    }
    Ok(())
}
