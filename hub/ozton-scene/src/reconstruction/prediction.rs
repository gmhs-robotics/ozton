//! The physics worker advances only forwards. Checkpoints contain solver
//! output in generalized coordinates, independent of the display frame rate.
use std::{
    sync::{Arc, Condvar, Mutex, Weak, mpsc},
    thread,
};

use ozton_robot_model::{MotorBrakeMode, MotorControlMode, components::ComponentProfiles};
use ozton_simulator::{PhysicsWorld, physics::PHYSICS_TICK};

use super::{input::Inputs, model::Model, track::Drive};

const PERIOD: f64 = ozton_log::shaft::PERIOD.as_secs_f64();

#[derive(Default)]
struct History {
    poses: Vec<Arc<ComponentProfiles>>,
    requested: Option<usize>,
    error: Option<String>,
}

#[derive(Default)]
struct Output {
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
                    solve(&model, &inputs, start, requests, &sink)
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
                .is_ok_and(|h| h.error.is_none() && h.poses.len() <= self.index(time))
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
        let mut history = output.history.lock().map_err(|e| e.to_string())?;
        if history.poses.len() <= target && history.error.is_none() {
            let end = self.index(until.min(time + ozton_analysis::mechanism_playback::MAX_GAP_S));
            if history.requested.is_none_or(|last| last < end) {
                self.request.send(end).map_err(|e| e.to_string())?;
                history.requested = Some(end);
            }
            if wait {
                history = output
                    .changed
                    .wait_while(history, |h| h.poses.len() <= target && h.error.is_none())
                    .map_err(|e| e.to_string())?;
            }
        }
        if let Some(pose) = history.poses.get(target) {
            return Ok(Some(pose.clone()));
        }
        if let Some(error) = &history.error {
            return Err(error.clone());
        }
        // While following a live stream, keep the latest completed passive
        // coordinates. The caller overlays the current measured axes.
        Ok(history.poses.last().cloned())
    }
}

fn solve(
    model: &Model,
    inputs: &Mutex<Inputs>,
    start: f64,
    requests: mpsc::Receiver<usize>,
    output: &Weak<Output>,
) -> Result<(), String> {
    let mut world = PhysicsWorld::clamped(model.robot.clone()).map_err(|e| e.to_string())?;
    let interval = world
        .robot
        .physics
        .fidelity
        .resolution()
        .contacts
        .interval_ms() as f64
        * PHYSICS_TICK.as_secs_f64();
    let mut frame = 0usize;
    for end in requests {
        while frame <= end {
            let elapsed = frame as f64 * PERIOD;
            while elapsed - world.sim_time_s > 1e-9 {
                let dt = (elapsed - world.sim_time_s).min(interval);
                let time = start + world.sim_time_s;
                let (shafts, slides) = {
                    let input = inputs.lock().map_err(|e| e.to_string())?;
                    let state = model.state(&input, time + dt);
                    for p in input.ports.iter().filter(|p| !p.sensor) {
                        let m = &mut world.motors[usize::from(p.number - 1)];
                        m.mode = MotorControlMode::Off;
                        m.brake_mode = MotorBrakeMode::Coast;
                        if state.axes[p.joint].is_some_and(|a| a.origin >= super::Origin::Derived) {
                            continue;
                        }
                        if let Some((drive, reverse)) = p.encoder.drive(time) {
                            m.reverse = reverse;
                            match drive {
                                Drive::Voltage(v) => {
                                    m.mode = MotorControlMode::Voltage;
                                    m.target_voltage_mv = (v * 1000.).round() as i32;
                                }
                                Drive::Velocity(rpm) => {
                                    m.mode = MotorControlMode::Velocity;
                                    m.target_velocity_rpm = rpm.round() as i32;
                                }
                                Drive::Position(rev, rpm) => {
                                    m.mode = MotorControlMode::Position;
                                    m.target_position_rev = rev;
                                    m.target_velocity_rpm = rpm.round() as i32;
                                }
                                Drive::Brake => m.brake_mode = MotorBrakeMode::Brake,
                            }
                        }
                    }
                    let slides: Vec<_> = input
                        .slides
                        .iter()
                        .filter_map(|(id, track)| {
                            let p = track.at(time + dt)?;
                            (p.origin == super::Origin::Measured).then(|| (id.clone(), p.position))
                        })
                        .collect();
                    (state.constraints, slides)
                };
                world
                    .step_observed(dt, &shafts, &slides)
                    .map_err(|e| e.to_string())?;
            }
            let mut coords = ComponentProfiles::default();
            world
                .read_coordinates(&mut coords)
                .map_err(|e| e.to_string())?;
            let Some(out) = output.upgrade() else {
                return Ok(());
            };
            out.history
                .lock()
                .map_err(|e| e.to_string())?
                .poses
                .push(Arc::new(coords));
            out.changed.notify_all();
            frame += 1;
        }
    }
    Ok(())
}
